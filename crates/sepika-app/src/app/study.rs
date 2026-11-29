mod adoption;
mod comparison;
use super::*;
use serde::{Deserialize, Serialize};
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StudySettings {
    pub design_term: LoadTerm,
    pub design_frame: sepika_design_jp::secondary::holding_capacity::FrameType,
    pub design_rank: sepika_design_jp::secondary::holding_capacity::MemberRank,
    pub design_rank_auto: bool,
    pub wall_structure: bool,
    pub ultimate_include_bond: bool,
    pub ultimate_upper_factor: f64,
    pub ultimate_biaxial_shear: bool,
    pub ultimate_biaxial_bending: bool,
    pub ultimate_use_pushover: bool,
    pub analysis_cfg: AnalysisSettings,
}
impl StudySettings {
    fn same_input_conditions(&self, other: &Self) -> bool {
        let mut a = self.clone();
        let mut b = other.clone();
        a.design_term = LoadTerm::Long;
        b.design_term = LoadTerm::Long;
        bincode::serialize(&a).expect("設定") == bincode::serialize(&b).expect("設定")
    }
    pub(super) fn capture(core: &AppCore) -> Self {
        Self {
            design_term: core.design_term,
            design_frame: core.design_frame,
            design_rank: core.design_rank,
            design_rank_auto: core.design_rank_auto,
            wall_structure: core.wall_structure,
            ultimate_include_bond: core.ultimate_include_bond,
            ultimate_upper_factor: core.ultimate_upper_factor,
            ultimate_biaxial_shear: core.ultimate_biaxial_shear,
            ultimate_biaxial_bending: core.ultimate_biaxial_bending,
            ultimate_use_pushover: core.ultimate_use_pushover,
            analysis_cfg: core.analysis_cfg,
        }
    }
    pub(super) fn apply(&self, core: &mut AppCore) {
        core.design_term = self.design_term;
        core.design_frame = self.design_frame;
        core.design_rank = self.design_rank;
        core.design_rank_auto = self.design_rank_auto;
        core.wall_structure = self.wall_structure;
        core.ultimate_include_bond = self.ultimate_include_bond;
        core.ultimate_upper_factor = self.ultimate_upper_factor;
        core.ultimate_biaxial_shear = self.ultimate_biaxial_shear;
        core.ultimate_biaxial_bending = self.ultimate_biaxial_bending;
        core.ultimate_use_pushover = self.ultimate_use_pushover;
        core.analysis_cfg = self.analysis_cfg;
    }
}

#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Location {
    #[default]
    Main,
    Proposal(usize, usize),
    History(usize, usize),
    StartedInput(usize, usize),
}

#[derive(Clone, Serialize, Deserialize)]
pub struct StudyInput {
    pub model: sepika_core::model::Model,
    pub settings: StudySettings,
    pub references: references::ProjectReferences,
}
impl StudyInput {
    fn capture(core: &AppCore) -> Self {
        let mut references = core.scoped.references.clone();
        references.generation +=
            core.scoped.undo.revision() - core.scoped.reference_preparation_revisions;
        references.saved_input = None;
        Self {
            model: core.model.clone(),
            settings: StudySettings::capture(core),
            references,
        }
    }
    fn core(&self) -> AppCore {
        let mut core = AppCore {
            model: self.model.clone(),
            ..Default::default()
        };
        self.settings.apply(&mut core);
        core.scoped.references = self.references.clone();
        core
    }
}

pub struct Slot {
    pub core: AppCore,
    pub ui: UiModelScoped,
}
impl Slot {
    fn new(input: &StudyInput) -> Self {
        Self {
            core: input.core(),
            ui: UiModelScoped::default(),
        }
    }
}

pub struct Proposal {
    pub name: String,
    pub state: Option<Slot>,
}
pub struct Study {
    pub purpose: String,
    pub notes: String,
    pub fixed: Vec<references::TargetReference>,
    pub baseline: StudyInput,
    pub quantity_evidence: Vec<references::QuantityEvidenceReference>,
    pub proposals: Vec<Proposal>,
    pub runs: Vec<StudyRun>,
    pub decisions: Vec<adoption::Decision>,
}
#[derive(Clone, Serialize, Deserialize)]
pub struct ReferencedResult {
    #[serde(default)]
    expected_checks: Option<comparison::ExpectedChecks>,
    pub input: StudyInput,
    pub bundle: ResultsBundle,
    pub last_static: Option<StaticKey>,
}
fn bundle_contains_reference(
    bundle: &ResultsBundle,
    reference: &references::ResultReference,
) -> bool {
    bundle
        .reference_runs
        .iter()
        .any(|(key, id)| *key == reference.kind && *id == reference.run)
        && bundle
            .reference_sources
            .iter()
            .any(|(key, source)| *key == reference.kind && *source == reference.source)
}
#[derive(Clone, Default, Serialize, Deserialize)]
pub struct ViewReferences {
    pub fixed: Vec<references::TargetReference>,
    pub results: Vec<references::ResultReference>,
    pub evidence: Vec<ReferencedResult>,
}
impl ViewReferences {
    fn capture(core: &AppCore, previous: &Self, original: Option<&ResultsBundle>) -> Self {
        let mut captured = Self {
            fixed: core.scoped.references.fixed.clone(),
            results: core.scoped.references.fixed_results.clone(),
            evidence: previous
                .evidence
                .iter()
                .filter(|e| {
                    core.scoped
                        .references
                        .fixed_results
                        .iter()
                        .any(|r| bundle_contains_reference(&e.bundle, r))
                })
                .cloned()
                .collect(),
        };
        if let Some(bundle) = &core.scoped.results {
            let needed = captured.results.iter().any(|r| {
                r.kind == ResultInputKey::Design
                    && bundle_contains_reference(bundle, r)
                    && !original.is_some_and(|b| bundle_contains_reference(b, r))
                    && !captured
                        .evidence
                        .iter()
                        .any(|e| bundle_contains_reference(&e.bundle, r))
            });
            if needed {
                captured.evidence.push(ReferencedResult {
                    expected_checks: Some(comparison::ExpectedChecks::capture(bundle)),
                    input: StudyInput::capture(core),
                    bundle: bundle.clone(),
                    last_static: core.scoped.last_static,
                });
            }
        }
        captured
    }
    fn apply(&self, core: &mut AppCore) {
        core.scoped.references.fixed = self.fixed.clone();
        core.scoped.references.fixed_results = self.results.clone();
    }
}
#[derive(Clone, Serialize, Deserialize)]
pub struct StudyRun {
    pub proposal: String,
    pub proposal_name: String,
    pub input_view_references: ViewReferences,
    pub result_view_references: ViewReferences,
    pub input: StudyInput,
    pub prepared: StudyInput,
    pub results: Option<ResultsBundle>,
    #[serde(default)]
    pub comparison_checks: Vec<ReferencedResult>,
    #[serde(default)]
    expected_result_checks: Option<comparison::ExpectedChecks>,
    pub preparation: Option<PreparationResult>,
    #[serde(skip)]
    frame_analysis: Option<FramePreparationState>,
    pub last_static: Option<StaticKey>,
    pub app_version: String,
    pub created: SystemTime,
    pub notice: Option<String>,
    pub error: Option<String>,
    pub quantity_csv: String,
    pub log: Vec<LogEntry>,
    pub diagnostics: Vec<Diagnostic>,
}
impl StudyRun {
    fn result_scope_error(&self, reference: &references::ResultReference) -> Option<String> {
        if reference.kind != ResultInputKey::Design {
            return None;
        }
        if self
            .results
            .as_ref()
            .is_some_and(|b| bundle_contains_reference(b, reference))
        {
            return self.original_scope_error();
        }
        self.comparison_checks
            .iter()
            .chain(&self.result_view_references.evidence)
            .chain(&self.input_view_references.evidence)
            .find(|e| bundle_contains_reference(&e.bundle, reference))
            .and_then(|e| comparison::validate_expected_checks(e).err())
    }
    fn original_scope_error(&self) -> Option<String> {
        self.results.as_ref().and_then(|bundle| {
            comparison::validate_expected_bundle(self.expected_result_checks.as_ref(), bundle).err()
        })
    }
    fn referenced_result(
        &self,
        reference: &references::ResultReference,
    ) -> Option<(&StudyInput, &ResultsBundle, Option<StaticKey>)> {
        if let Some(bundle) = self
            .results
            .as_ref()
            .filter(|b| bundle_contains_reference(b, reference))
        {
            return Some((&self.prepared, bundle, self.last_static));
        }
        self.comparison_checks
            .iter()
            .chain(&self.result_view_references.evidence)
            .chain(&self.input_view_references.evidence)
            .find(|e| bundle_contains_reference(&e.bundle, reference))
            .map(|e| (&e.input, &e.bundle, e.last_static))
    }
}
pub struct RunningStudy {
    study: usize,
    name: String,
    #[cfg(feature = "gui")]
    input: std::sync::Arc<StudyInput>,
    worker: Box<App>,
    preparing: Option<std::sync::mpsc::Receiver<Result<StudyWorkerOutcome, String>>>,
}
#[derive(Default)]
pub struct Studies {
    pub items: Vec<Study>,
    pub active: Location,
    pub main: Option<Slot>,
    pub running: Option<RunningStudy>,
    pub dirty: bool,
    pub window_open: bool,
    #[cfg(feature = "gui")]
    comparison: Option<Box<comparison::ComparisonView>>,
}
#[derive(Serialize, Deserialize)]
pub struct SavedStudies {
    items: Vec<SavedStudy>,
}
#[derive(Serialize, Deserialize)]
struct SavedStudy {
    purpose: String,
    notes: String,
    fixed: Vec<references::TargetReference>,
    baseline: StudyInput,
    quantity_evidence: Vec<references::QuantityEvidenceReference>,
    proposals: Vec<(String, StudyInput)>,
    runs: Vec<StudyRun>,
    decisions: Vec<adoption::Decision>,
}

fn validate_study_inputs<'a>(
    purpose: &str,
    proposals: impl ExactSizeIterator<Item = (&'a str, &'a sepika_core::model::Model)>,
    baseline: &sepika_core::model::Model,
) -> Result<(), String> {
    if proposals.len() == 0 {
        return Err("検討の基準案がありません".into());
    }
    for (name, model) in proposals {
        let context = |reason| format!("検討「{purpose}」の案「{name}」: {reason}");
        model
            .validate_reference_ids()
            .map_err(|err| context(err.to_string()))?;
        model
            .validate_section_uses()
            .map_err(|err| context(err.to_string()))?;
        model.validate_wall_primary_materials().map_err(context)?;
    }
    let context = |reason| format!("検討「{purpose}」の比較案作成用の基準入力: {reason}");
    baseline
        .validate_section_uses()
        .map_err(|err| context(err.to_string()))?;
    baseline.validate_wall_primary_materials().map_err(context)
}

enum StudyWorkerOutcome {
    Confirmation(Box<AppCore>),
    Finished(Box<StudyRun>),
}

fn finish_study_run(worker: &mut App, input: &StudyInput, name: String) -> StudyRun {
    let comparison_checks = comparison::capture_checks(worker);
    let log = worker.core.log.finish_recording();
    let diagnostics = worker
        .core
        .scoped
        .recorded_diagnostics
        .take()
        .unwrap_or_else(|| worker.core.scoped.diagnostics.clone());
    let frame_analysis = worker.current_frame_preparation().cloned();
    StudyRun {
        expected_result_checks: worker
            .core
            .scoped
            .results
            .as_ref()
            .map(comparison::ExpectedChecks::capture),
        comparison_checks,
        log,
        diagnostics,
        input_view_references: ViewReferences::default(),
        result_view_references: ViewReferences::default(),
        proposal_name: name,
        proposal: input.references.proposal.clone(),
        input: input.clone(),
        prepared: StudyInput::capture(&worker.core),
        results: worker.core.scoped.results.take(),
        preparation: worker.core.scoped.preparation.take(),
        frame_analysis,
        last_static: worker.core.scoped.last_static,
        app_version: env!("CARGO_PKG_VERSION").into(),
        created: SystemTime::now(),
        quantity_csv: crate::summary::build_quantity_csv(&worker.core.model),
        notice: worker.core.scoped.last_notice.take(),
        error: worker.core.scoped.last_error.take(),
    }
}
fn prepare_study_worker(
    core: Option<Box<AppCore>>,
    input: std::sync::Arc<StudyInput>,
    name: String,
    resume: bool,
) -> std::sync::mpsc::Receiver<Result<StudyWorkerOutcome, String>> {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut worker = App {
                core: core.map(|c| *c).unwrap_or_else(|| input.core()),
                ..Default::default()
            };
            worker.core.log.begin_recording();
            worker
                .core
                .scoped
                .recorded_diagnostics
                .get_or_insert_with(Vec::new);
            #[cfg(feature = "gui")]
            if resume {
                worker.resume_pending_analysis();
            } else {
                worker.request_analysis(PendingAnalysis::StaticAll);
            }
            #[cfg(not(feature = "gui"))]
            {
                let _ = resume;
                worker.start_static_all_job();
            }
            if worker.core.scoped.pending_unset_analysis.is_some() {
                return StudyWorkerOutcome::Confirmation(Box::new(worker.core));
            }
            while worker.core.scoped.job.is_some() {
                worker.poll_job();
                if worker.core.scoped.job.is_some() {
                    std::thread::sleep(std::time::Duration::from_millis(10));
                }
            }
            StudyWorkerOutcome::Finished(Box::new(finish_study_run(&mut worker, &input, name)))
        }))
        .map_err(|_| "検討の計算スレッドが異常終了しました".to_string());
        let _ = tx.send(result);
    });
    rx
}

impl App {
    pub fn study_read_only(&self) -> bool {
        matches!(
            self.studies.active,
            Location::History(..) | Location::StartedInput(..) | Location::Proposal(_, 0)
        )
    }
    pub fn study_is_main(&self) -> bool {
        self.studies.active == Location::Main
    }
    pub fn create_study(&mut self, purpose: String, targets: Vec<ElemId>) -> Result<usize, String> {
        if !self.study_is_main() {
            return Err("検討は本案から作成してください".into());
        }
        if self.core.scoped.job.is_some() {
            return Err("解析実行中です".into());
        }
        let fixed = targets
            .into_iter()
            .map(|id| {
                let e = self.core.model.element(id).ok_or("固定対象がありません")?;
                if e.kind != sepika_core::model::ElementKind::Beam
                    || !e
                        .section
                        .and_then(|id| self.core.model.section(id))
                        .is_some_and(|s| sepika_edit::valid_study_section(&self.core.model, s))
                {
                    return Err("固定対象には既存の鉄骨大梁を指定してください".to_string());
                }
                self.target_reference(references::ReferenceTarget::Member(id))
            })
            .collect::<Result<Vec<_>, String>>()?;
        let baseline = StudyInput::capture(&self.core);
        let mut input = baseline.clone();
        input.references.proposal = uuid::Uuid::new_v4().to_string();
        input.references.generation = 0;
        Ok(self.insert_study(purpose, fixed, baseline, input))
    }
    fn insert_study(
        &mut self,
        purpose: String,
        fixed: Vec<references::TargetReference>,
        baseline: StudyInput,
        input: StudyInput,
    ) -> usize {
        let mut state = Slot::new(&input);
        state.core.scoped.undo.restrict_sections(Vec::new());
        let index = self.studies.items.len();
        self.studies.items.push(Study {
            purpose,
            notes: String::new(),
            fixed,
            baseline,
            quantity_evidence: Vec::new(),
            proposals: vec![Proposal {
                name: "基準案".into(),
                state: Some(state),
            }],
            runs: Vec::new(),
            decisions: Vec::new(),
        });
        self.mark_study_dirty();
        self.studies.window_open = true;
        index
    }
    /// 表示中の検討へ固定数量根拠を明示保存する。本案表示中は保存先未指定として拒否する。
    pub fn save_study_quantity_reference(
        &mut self,
        reference: references::QuantityEvidenceReference,
    ) -> Result<(), String> {
        let s = match self.studies.active {
            Location::Proposal(s, _) | Location::History(s, _) | Location::StartedInput(s, _) => s,
            Location::Main => {
                return Err("保存先の検討で基準案・比較案または計算履歴を表示してください".into())
            }
        };
        if reference.contract != references::QUANTITY_EVIDENCE_CONTRACT_VERSION
            || reference.source.project != self.core.scoped.references.project
            || reference.identity != reference.identity()
        {
            return Err("数量の案・入力版と固定入力の識別が一致しません".into());
        }
        if !self.studies.items[s]
            .proposals
            .iter()
            .enumerate()
            .any(|(p, proposal)| {
                let core = if self.studies.active == Location::Proposal(s, p) {
                    &self.core
                } else {
                    &proposal.state.as_ref().expect("非表示案").core
                };
                core.scoped.references.proposal == reference.source.proposal
            })
        {
            return Err("数量根拠の元の案が属する検討を表示してください".into());
        }
        let saved = &mut self.studies.items[s].quantity_evidence;
        if !saved.iter().any(|q| q.identity == reference.identity) {
            saved.push(reference);
            self.mark_study_dirty();
        }
        Ok(())
    }
    fn mark_study_dirty(&mut self) {
        self.studies.dirty = true;
        self.core.scoped.staleness.mark_non_calc_edited();
    }
    fn take_active_slot(&mut self) -> Slot {
        Slot {
            core: std::mem::take(&mut self.core),
            ui: std::mem::take(&mut self.ui.scoped),
        }
    }
    pub(crate) fn put_slot(&mut self, slot: Slot) {
        self.core = slot.core;
        self.ui.scoped = slot.ui;
    }
    fn store_slot(&mut self, location: Location, slot: Slot) -> Option<Slot> {
        match location {
            Location::Main => self.studies.main = Some(slot),
            Location::Proposal(s, p) => self.studies.items[s].proposals[p].state = Some(slot),
            Location::History(..) | Location::StartedInput(..) => return Some(slot),
        }
        None
    }
    pub fn switch_study(&mut self, next: Location) -> Result<(), String> {
        self.switch_study_with_view(next).map(|_| ())
    }
    pub(crate) fn switch_study_with_view(
        &mut self,
        next: Location,
    ) -> Result<Option<Slot>, String> {
        if self.studies.active == next {
            return Ok(None);
        }
        if self.core.scoped.job.is_some() {
            return Err("本案の解析実行中は案を切り替えられません".into());
        }
        let scope_error = if let Location::History(s, r) = next {
            self.studies
                .items
                .get(s)
                .and_then(|s| s.runs.get(r))
                .and_then(StudyRun::original_scope_error)
        } else {
            None
        };
        let mut next_slot = match next {
            Location::Main => self.studies.main.take().ok_or("本案がありません")?,
            Location::Proposal(s, p) => self
                .studies
                .items
                .get_mut(s)
                .and_then(|s| s.proposals.get_mut(p))
                .and_then(|p| p.state.take())
                .ok_or("案がありません")?,
            Location::StartedInput(s, r) => {
                let run = self
                    .studies
                    .items
                    .get(s)
                    .and_then(|s| s.runs.get(r))
                    .ok_or("計算履歴がありません")?;
                let mut slot = Slot::new(&run.input);
                run.input_view_references.apply(&mut slot.core);
                slot.core.log.entries = run.log.clone();
                slot.core.scoped.diagnostics = run.diagnostics.clone();
                slot.core.scoped.staleness.diagnostics_stale = false;
                slot.core.scoped.undo.restrict_sections(Vec::new());
                slot
            }
            Location::History(s, r) => {
                let run = self
                    .studies
                    .items
                    .get(s)
                    .and_then(|s| s.runs.get(r))
                    .ok_or("計算履歴がありません")?;
                let mut slot = Slot::new(&run.prepared);
                run.result_view_references.apply(&mut slot.core);
                slot.core.log.entries = run.log.clone();
                slot.core.scoped.diagnostics = run.diagnostics.clone();
                slot.core.scoped.staleness.diagnostics_stale = false;
                slot.core.scoped.results = run.results.clone();
                slot.core.scoped.preparation = run
                    .preparation
                    .as_ref()
                    .filter(|prep| prep.is_current_contract())
                    .cloned();
                slot.core.scoped.last_static = run.last_static;
                slot.core.scoped.staleness.results_stale = false;
                slot.core.scoped.staleness.preparation_stale =
                    slot.core.scoped.preparation.is_none();
                slot.core.scoped.prepared_frame_analysis = run.frame_analysis.clone();
                slot.core.scoped.staleness.frame_preparation_stale = run.frame_analysis.is_none();
                slot.core.scoped.undo.restrict_sections(Vec::new());
                slot
            }
        };
        self.retain_study_view_references();
        next_slot.core.scoped.project_path = self.core.scoped.project_path.clone();
        next_slot.core.scoped.pending_save_recording =
            self.core.scoped.pending_save_recording.take();
        let previous = self.studies.active;
        let slot = self.take_active_slot();
        let previous_view = self.store_slot(previous, slot);
        self.put_slot(next_slot);
        self.studies.active = next;
        if matches!(next, Location::History(..)) {
            self.validate_restored_results();
            if let Some(reason) = scope_error {
                self.reject_incomplete_study_design(reason);
            }
            #[cfg(feature = "gui")]
            self.set_study_result_selection(self.core.scoped.last_static);
        }
        Ok(previous_view)
    }
    fn proposal_core(&self, s: usize, p: usize) -> &AppCore {
        if self.studies.active == Location::Proposal(s, p) {
            &self.core
        } else {
            &self.studies.items[s].proposals[p]
                .state
                .as_ref()
                .expect("非表示案")
                .core
        }
    }
    fn proposal_input(&self, s: usize, p: usize) -> StudyInput {
        StudyInput::capture(self.proposal_core(s, p))
    }
    pub fn create_comparison(&mut self, s: usize, name: String) -> Result<usize, String> {
        let study = self.studies.items.get(s).ok_or("検討がありません")?;
        let mut input = study.baseline.clone();
        input.references.proposal = uuid::Uuid::new_v4().to_string();
        input.references.generation = 0;
        let targets = study
            .fixed
            .iter()
            .filter_map(|r| {
                if let references::ReferenceTarget::Member(id) = r.target {
                    Some(id)
                } else {
                    None
                }
            })
            .collect();
        let mut state = Slot::new(&input);
        state.core.scoped.undo.restrict_sections(targets);
        let p = study.proposals.len();
        self.studies.items[s].proposals.push(Proposal {
            name,
            state: Some(state),
        });
        self.mark_study_dirty();
        Ok(p)
    }
    pub fn delete_comparison(&mut self, s: usize, p: usize) -> Result<(), String> {
        if p == 0 {
            return Err("基準案は削除できません".into());
        }
        if self.studies.running.as_ref().is_some_and(|r| r.study == s) {
            return Err("この検討は計算中です".into());
        }
        let input = self.proposal_input(s, p);
        if self.studies.items[s]
            .quantity_evidence
            .iter()
            .any(|q| q.source.proposal == input.references.proposal)
            || self.studies.items[s]
                .runs
                .iter()
                .any(|r| r.proposal == input.references.proposal)
        {
            return Err("保持した計算結果の根拠となる案は削除できません".into());
        }
        if self.studies.active != Location::Main {
            self.switch_study(Location::Main)?;
        }
        self.studies.items[s].proposals.remove(p);
        self.mark_study_dirty();
        Ok(())
    }
    pub(crate) fn retain_study_view_references(&mut self) {
        let (s, r, history) = match self.studies.active {
            Location::History(s, r) => (s, r, true),
            Location::StartedInput(s, r) => (s, r, false),
            _ => return,
        };
        let run = &self.studies.items[s].runs[r];
        let old = if history {
            &run.result_view_references
        } else {
            &run.input_view_references
        };
        let refs_changed = old.fixed != self.core.scoped.references.fixed
            || old.results != self.core.scoped.references.fixed_results;
        let needed = self.core.scoped.results.as_ref().is_some_and(|bundle| {
            self.core
                .scoped
                .references
                .fixed_results
                .iter()
                .any(|reference| {
                    reference.kind == ResultInputKey::Design
                        && bundle_contains_reference(bundle, reference)
                        && !run
                            .results
                            .as_ref()
                            .is_some_and(|b| bundle_contains_reference(b, reference))
                        && !old
                            .evidence
                            .iter()
                            .any(|e| bundle_contains_reference(&e.bundle, reference))
                })
        });
        if !refs_changed && !needed {
            return;
        }
        let saved = ViewReferences::capture(&self.core, old, run.results.as_ref());
        let changed = old.fixed != saved.fixed
            || old.results != saved.results
            || old.evidence.len() != saved.evidence.len();
        if changed {
            let run = &mut self.studies.items[s].runs[r];
            if history {
                run.result_view_references = saved;
            } else {
                run.input_view_references = saved;
            }
            self.studies.dirty = true;
        }
    }
    #[cfg(feature = "gui")]
    fn set_study_result_selection(&mut self, last: Option<StaticKey>) {
        self.core.scoped.last_static = last;
        self.ui.scoped.nav.focus_result = last;
        #[cfg(feature = "gui")]
        {
            self.active_viewport_mut().static_key = last;
            self.active_viewport_mut().static_unavailable = last.is_none();
        }
    }
    #[cfg(feature = "gui")]
    pub(crate) fn activate_study_result_reference(
        &mut self,
        reference: &references::ResultReference,
    ) {
        let scope_error = self.study_result_location(reference).and_then(|location| {
            if let Location::History(s, r) = location {
                self.studies.items[s].runs[r].result_scope_error(reference)
            } else {
                None
            }
        });

        if self
            .core
            .scoped
            .results
            .as_ref()
            .is_some_and(|b| bundle_contains_reference(b, reference))
        {
            if let Some(reason) = scope_error {
                self.reject_incomplete_study_design(reason);
            }
            if reference.kind == ResultInputKey::Design {
                self.set_study_result_selection(self.core.scoped.last_static);
            }
            return;
        }
        let Some(Location::History(s, r)) = self.study_result_location(reference) else {
            return;
        };
        self.retain_study_view_references();
        let run = &self.studies.items[s].runs[r];
        if let Some((input, bundle, last)) = run.referenced_result(reference) {
            self.core.model = input.model.clone();
            input.settings.apply(&mut self.core);
            self.core.scoped.references = input.references.clone();
            run.result_view_references.apply(&mut self.core);
            self.core.scoped.results = Some(bundle.clone());
            self.core.scoped.last_static = last;
            self.validate_restored_results();
            if let Some(reason) = scope_error {
                self.reject_incomplete_study_design(reason);
            }
            self.set_study_result_selection(self.core.scoped.last_static);
        }
    }
    fn saved_study_runs(&self, s: usize) -> Vec<StudyRun> {
        let mut runs = self.studies.items[s].runs.clone();
        for run in &mut runs {
            run.frame_analysis = None;
        }
        match self.studies.active {
            Location::History(active, r) if active == s => {
                runs[r].result_view_references = ViewReferences::capture(
                    &self.core,
                    &runs[r].result_view_references,
                    runs[r].results.as_ref(),
                )
            }
            Location::StartedInput(active, r) if active == s => {
                runs[r].input_view_references = ViewReferences::capture(
                    &self.core,
                    &runs[r].input_view_references,
                    runs[r].results.as_ref(),
                )
            }
            _ => {}
        }
        runs
    }
    pub fn study_target_location(&self, target: &references::TargetReference) -> Option<Location> {
        // 派生値の再算定で共通参照の入力版は変わらないため、両ビューが同じ参照を持つときは表示先を維持する。
        if matches!(
            self.studies.active,
            Location::StartedInput(..) | Location::History(..)
        ) && self.core.scoped.references.fixed.contains(target)
        {
            return Some(self.studies.active);
        }
        self.studies
            .items
            .iter()
            .enumerate()
            .find_map(|(s, study)| {
                study.runs.iter().enumerate().find_map(|(r, run)| {
                    if run.result_view_references.fixed.contains(target) {
                        Some(Location::History(s, r))
                    } else if run.input_view_references.fixed.contains(target) {
                        Some(Location::StartedInput(s, r))
                    } else {
                        None
                    }
                })
            })
    }
    pub fn saved_studies(&self) -> SavedStudies {
        SavedStudies {
            items: self
                .studies
                .items
                .iter()
                .enumerate()
                .map(|(s, study)| SavedStudy {
                    purpose: study.purpose.clone(),
                    notes: study.notes.clone(),
                    fixed: study.fixed.clone(),
                    baseline: study.baseline.clone(),
                    quantity_evidence: study.quantity_evidence.clone(),
                    proposals: study
                        .proposals
                        .iter()
                        .enumerate()
                        .map(|(p, proposal)| (proposal.name.clone(), self.proposal_input(s, p)))
                        .collect(),
                    runs: self.saved_study_runs(s),
                    decisions: study
                        .decisions
                        .iter()
                        .map(adoption::Decision::snapshot)
                        .collect(),
                })
                .collect(),
        }
    }
    pub(super) fn validate_saved_study_inputs(&self) -> Result<(), String> {
        for (s, study) in self.studies.items.iter().enumerate() {
            validate_study_inputs(
                &study.purpose,
                study
                    .proposals
                    .iter()
                    .enumerate()
                    .map(|(p, proposal)| (proposal.name.as_str(), &self.proposal_core(s, p).model)),
                &study.baseline.model,
            )?;
        }
        Ok(())
    }

    pub fn restore_studies(&mut self, saved: SavedStudies) -> Result<(), String> {
        let mut items = Vec::new();
        for study in saved.items {
            validate_study_inputs(
                &study.purpose,
                study
                    .proposals
                    .iter()
                    .map(|(name, input)| (name.as_str(), &input.model)),
                &study.baseline.model,
            )?;
            let targets: Vec<_> = study
                .fixed
                .iter()
                .filter_map(|r| {
                    if let references::ReferenceTarget::Member(id) = r.target {
                        Some(id)
                    } else {
                        None
                    }
                })
                .collect();
            let mut proposals = Vec::new();
            for (p, (name, input)) in study.proposals.into_iter().enumerate() {
                let mut slot = Slot::new(&input);
                slot.core.scoped.undo.restrict_sections(if p == 0 {
                    Vec::new()
                } else {
                    targets.clone()
                });
                proposals.push(Proposal {
                    name,
                    state: Some(slot),
                });
            }
            for evidence in &study.quantity_evidence {
                evidence.model.validate_wall_primary_materials()?;
            }
            for run in &study.runs {
                run.input.model.validate_wall_primary_materials()?;
                run.prepared.model.validate_wall_primary_materials()?;
                for result in run
                    .comparison_checks
                    .iter()
                    .chain(&run.input_view_references.evidence)
                    .chain(&run.result_view_references.evidence)
                {
                    result.input.model.validate_wall_primary_materials()?;
                }
            }
            items.push(Study {
                purpose: study.purpose,
                notes: study.notes,
                fixed: study.fixed,
                baseline: study.baseline,
                quantity_evidence: study.quantity_evidence,
                proposals,
                runs: study.runs,
                decisions: study.decisions,
            });
        }
        self.studies = Studies {
            items,
            ..Default::default()
        };
        Ok(())
    }
    pub fn start_study_calculation(&mut self, s: usize, p: usize) -> Result<(), String> {
        if self.studies.running.is_some()
            || self.core.scoped.job.is_some()
            || self
                .studies
                .main
                .as_ref()
                .is_some_and(|m| m.core.scoped.job.is_some())
        {
            return Err("別の解析を実行中です".into());
        }
        let input = std::sync::Arc::new(self.proposal_input(s, p));
        let name = self.studies.items[s].proposals[p].name.clone();
        let preparing = Some(prepare_study_worker(
            None,
            input.clone(),
            name.clone(),
            false,
        ));
        self.studies.running = Some(RunningStudy {
            study: s,
            name,
            #[cfg(feature = "gui")]
            input,
            worker: Box::default(),
            preparing,
        });
        self.mark_study_dirty();
        Ok(())
    }
    #[cfg(feature = "gui")]
    pub fn resume_study_calculation(&mut self) {
        if let Some(running) = &mut self.studies.running {
            if running.preparing.is_none()
                && running.worker.core.scoped.pending_unset_analysis.is_some()
            {
                let core = std::mem::take(&mut running.worker.core);
                running.preparing = Some(prepare_study_worker(
                    Some(Box::new(core)),
                    running.input.clone(),
                    running.name.clone(),
                    true,
                ));
            }
        }
    }
    pub fn poll_study_calculation(&mut self) -> bool {
        let Some(mut running) = self.studies.running.take() else {
            return false;
        };
        if let Some(preparing) = &running.preparing {
            match preparing.try_recv() {
                Ok(Ok(StudyWorkerOutcome::Confirmation(core))) => {
                    running.worker.core = *core;
                    running.preparing = None;
                    self.studies.window_open = true;
                }
                Ok(Ok(StudyWorkerOutcome::Finished(run))) => {
                    self.studies.items[running.study].runs.push(*run);
                    self.mark_study_dirty();
                    return true;
                }
                Ok(Err(reason)) => {
                    self.fail_study_worker(running, reason);
                    return true;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.fail_study_worker(running, "計算スレッドが異常終了しました".into());
                    return true;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        } else if running.worker.core.scoped.pending_unset_analysis.is_some() {
            self.studies.window_open = true;
        }
        self.studies.running = Some(running);
        false
    }
    pub fn study_main_changed(&self, s: usize) -> bool {
        let main = if self.study_is_main() {
            &self.core
        } else {
            &self.studies.main.as_ref().expect("本案").core
        };
        let baseline = &self.studies.items[s].baseline;
        !adoption::same_input(&StudyInput::capture(main), baseline)
    }
    fn fail_study_worker(&mut self, running: RunningStudy, reason: String) {
        self.report_error(format!("検討「{}」: {reason}", running.name));
    }
}

impl App {
    fn reject_incomplete_study_design(&mut self, reason: String) {
        if let Some(bundle) = &mut self.core.scoped.results {
            bundle.clear_design_results();
        }
        self.core.scoped.staleness.design_stale = true;
        self.core.scoped.result_contract_notice = Some(reason);
    }
    pub fn study_result_location(
        &self,
        reference: &references::ResultReference,
    ) -> Option<Location> {
        self.studies
            .items
            .iter()
            .enumerate()
            .find_map(|(s, study)| {
                study.runs.iter().enumerate().find_map(|(r, run)| {
                    (run.results
                        .as_ref()
                        .is_some_and(|b| bundle_contains_reference(b, reference))
                        || run
                            .comparison_checks
                            .iter()
                            .chain(&run.result_view_references.evidence)
                            .chain(&run.input_view_references.evidence)
                            .any(|e| bundle_contains_reference(&e.bundle, reference)))
                    .then_some(Location::History(s, r))
                })
            })
    }
    pub(crate) fn study_result_view(&self, reference: &references::ResultReference) -> Option<App> {
        let Location::History(s, r) = self.study_result_location(reference)? else {
            unreachable!()
        };
        let scope_error = self.studies.items[s].runs[r].result_scope_error(reference);
        if scope_error.is_none()
            && self.core.scoped.references.project == reference.source.project
            && self.core.scoped.references.proposal == reference.source.proposal
            && self
                .core
                .scoped
                .results
                .as_ref()
                .is_some_and(|b| bundle_contains_reference(b, reference))
        {
            return None;
        }
        let (input, bundle, last) = self.studies.items[s].runs[r].referenced_result(reference)?;
        let mut app = App {
            core: input.core(),
            ..Default::default()
        };
        app.core.scoped.results = Some(bundle.clone());
        app.core.scoped.last_static = last;
        app.validate_restored_results();
        if let Some(reason) = scope_error {
            app.reject_incomplete_study_design(reason);
        }
        Some(app)
    }
    pub(crate) fn resolve_study_result(
        &self,
        reference: &references::ResultReference,
    ) -> Option<Result<references::ReferenceTarget, String>> {
        self.study_result_view(reference)
            .map(|app| app.resolve_result_reference(reference))
    }
    pub fn project_unsaved(&self) -> bool {
        self.studies.dirty
            || self.core.scoped.staleness.unsaved_changes
            || self
                .studies
                .main
                .as_ref()
                .is_some_and(|s| s.core.scoped.staleness.unsaved_changes)
            || self.studies.items.iter().any(|s| {
                s.proposals.iter().any(|p| {
                    p.state
                        .as_ref()
                        .is_some_and(|s| s.core.scoped.staleness.unsaved_changes)
                })
            })
    }
}

#[cfg(feature = "gui")]
impl App {
    pub(crate) fn study_display_name(&self) -> String {
        match self.studies.active {
            Location::Main => "本案".into(),
            Location::Proposal(_, 0) => "基準案（読取専用）".into(),
            Location::Proposal(s, p) => {
                format!("比較案「{}」", self.studies.items[s].proposals[p].name)
            }
            Location::History(s, r) => format!(
                "{} の準備後入力・結果（読取専用）",
                self.studies.items[s].runs[r].proposal_name
            ),
            Location::StartedInput(s, r) => format!(
                "{} の計算開始時入力（読取専用）",
                self.studies.items[s].runs[r].proposal_name
            ),
        }
    }
    pub(crate) fn study_window(&mut self, ctx: &egui::Context) {
        if !self.studies.window_open {
            return;
        }
        let mut open = true;
        let window = egui::Window::new("検討・設計案")
            .default_width(620.0)
            .max_width((ctx.content_rect().width()-24.0).max(240.0))
            .open(&mut open)
            .collapsible(self.studies.running.is_none())
            .vscroll(true)
            .show(ctx, |ui| {
                let active = self.study_display_name();
                ui.strong(format!("表示・編集先: {active}"));
                if ui.button("本案を表示").clicked() {
                    if let Err(reason) = self.switch_study(Location::Main) { self.report_error(reason); }
                }
                let create_button = egui::Button::new("選択した鉄骨大梁・全ケース・全組合せで検討作成");
                if ui.add_enabled(self.study_is_main(), create_button).clicked() {
                    let targets = self.ui.scoped.selection.members().to_vec();
                    if let Err(reason) = self.create_study("断面の検討".into(), targets) { self.report_error(reason); }
                }
                ui.label("条件: 作成時の解析・検定設定、全荷重ケース・全組合せを固定して計算します。");
                let mut switch = None;
                let mut create = None;
                let mut delete = None;
                let mut calculate = None;
                let mut quantity = None;
                let mut compare = None;
                let current_main = self.main_study_input();
                for s in 0..self.studies.items.len() {
                    ui.separator();
                    let main_changed = self.study_main_changed(s);
                    let study = &mut self.studies.items[s];
                    let mut changed = ui.text_edit_singleline(&mut study.purpose).changed();
                    ui.label(format!("固定対象: {} 部材", study.fixed.len()));
                    changed |= ui.text_edit_multiline(&mut study.notes).changed();
                    if main_changed {
                        ui.colored_label(crate::theme::WARN_TEXT, "本案の入力・計算設定が基準案と異なります。本案を表示して新しい検討を作成してください。");
                    }
                    if ui.button("変更・結果を比較").clicked() { compare = Some(s); }
                    if ui.button("基準案から比較案を作成").clicked() { create = Some(s); }
                    for (p, proposal) in study.proposals.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            if p == 0 { ui.label(&proposal.name); }
                            else { changed |= ui.text_edit_singleline(&mut proposal.name).changed(); }
                            if ui.button("表示").clicked() { switch = Some(Location::Proposal(s, p)); }
                            if ui.button("計算").clicked() { calculate = Some((s, p)); }
                            if p > 0 && ui.button("削除").clicked() { delete = Some((s, p)); }
                        });
                    }
                    for (d, decision) in study.decisions.iter().enumerate() {
                        let status = if !decision.accepted { "不採用" } else if !decision.is_applied() { "採用をUndoで取消" } else { "採用済み（現在の本案との一致は別）" };
                        ui.collapsing(format!("判断 {} · {} · {}", d+1, decision.confirmation.run.proposal_name, status), |ui| {
                            ui.label(format!("理由: {}", decision.reason));
                            if let Some(adopted) = &decision.adopted_input { ui.label(if adoption::same_input(adopted, &current_main) { "現在の本案は採用時入力と一致" } else { "現在の本案は採用時入力から変更されています（Undo取消状態とは別）" }); }
                            ui.label("採用・計算完了・検定OKは別の状態です。判断時の入力と結果を表示します。");
                            ui.label(format!("判断時入力世代 {}", decision.confirmation.input.references.generation));
                            ui.label(format!("判断時の変位: 節点{}・全体{}・{} / 検定: {} / 固定対象 {} 部材", decision.confirmation.node, ["X", "Y", "Z"].get(decision.confirmation.component).unwrap_or(&"方向不明"), comparison::decision_case_label(&decision.confirmation), if decision.confirmation.envelope { "同ケース集合内の最大" } else { "指定ケースのみ" }, decision.confirmation.fixed.len()));
                            if let Some(r) = study.runs.iter().position(|r| r.created == decision.confirmation.run.created && r.proposal == decision.confirmation.run.proposal) {
                                if ui.button("判断時の計算開始入力").clicked() { switch = Some(Location::StartedInput(s,r)); }
                                if ui.button("判断時の準備後入力・結果").clicked() { switch = Some(Location::History(s,r)); }
                            }
                        });
                    }
                    for (q, reference) in study.quantity_evidence.iter().enumerate() {
                        if ui.button(format!("固定数量根拠 {} / 案 {} / 入力世代 {}", q + 1, reference.source.proposal, reference.source.generation)).clicked() {
                            quantity = Some((s, q));
                        }
                    }
                    for (r, run) in study.runs.iter().enumerate() {
                        ui.horizontal(|ui| {
                            let outcome = if run.error.is_some() { "エラーを含む履歴" } else { "保持した結果" };
                            ui.label(format!("計算 {} · {} · 入力世代 {}: {outcome}", r + 1, run.proposal_name, run.input.references.generation));
                            if ui.button("準備後入力・結果を表示").clicked() { switch = Some(Location::History(s, r)); }
                            if ui.button("計算開始時入力を表示").clicked() { switch = Some(Location::StartedInput(s, r)); }
                        });
                        ui.collapsing(format!("計算 {} の注意・診断",r+1),|ui| {
                            for entry in &run.log {
                                if entry.level!=LogLevel::Info {ui.colored_label(entry.level.color(),&entry.message);}
                            }
                            for diagnostic in &run.diagnostics {
                                if diagnostic.severity!=DiagSeverity::Info {ui.label(&diagnostic.message);}
                            }
                            if let Some(notice)=&run.notice {
                                if !run.log.iter().any(|e|e.message==*notice) {ui.label(notice);}
                            }
                            if let Some(error)=&run.error {
                                if !run.log.iter().any(|e|e.message==*error) {ui.colored_label(crate::theme::ERROR_RED,error);}
                            }
                        });
                    }
                    if changed { self.studies.dirty = true; }
                }
                if let Some(s) = compare {
                    match comparison::ComparisonView::new(self, s) {
                        Ok(view) => self.studies.comparison = Some(Box::new(view)),
                        Err(reason) => self.report_error(reason),
                    }
                }
                let result = if let Some(next) = switch { self.switch_study(next) }
                    else if let Some(s) = create { self.create_comparison(s, "比較案".into()).map(|_| ()) }
                    else if let Some((s, p)) = delete { self.delete_comparison(s, p) }
                    else if let Some((s, p)) = calculate { self.start_study_calculation(s, p) }
                    else { Ok(()) };
                if let Err(reason) = result { self.report_error(reason); }
                if let Some((s, q)) = quantity {
                    let reference = references::EvidenceReference::Quantity(Box::new(self.studies.items[s].quantity_evidence[q].clone()));
                    if let Err(reason) = self.open_result_evidence(&reference) { self.report_error(reason); }
                }
                let mut resume=false;
                if let Some(running) = &mut self.studies.running {
                    ui.separator();
                    ui.label(format!("{} を計算中です。別の計算は開始できません。", running.name));
                    if running.worker.core.scoped.pending_unset_analysis.is_some() {
                        let (floors, walls) = running.worker.core.model.unset_plate_assignment_regions();
                        ui.colored_label(crate::theme::WARN_TEXT, "未設定の床板・壁版割当領域が残っています。未設定の領域は床荷重・躯体自重と壁の剛性が解析に入らず、応力・変形を過小評価し得ます。計算前に内容を確認してください。");
                        ui.label(format!("床板割当領域: {floors:?} / 壁版割当領域: {walls:?}"));
                        if ui.button("続行して計算").clicked() { resume=true; }
                        if ui.button("キャンセル").clicked() { self.studies.running = None; }
                    }
                }
                if resume {self.resume_study_calculation();}
            });
        if let Some(window) = window {
            crate::theme::window_outline(&window.response);
        }
        self.studies.window_open = open;
    }
}

impl App {
    pub fn resolve_study_fixed_target(
        &self,
        study: usize,
        target: &references::TargetReference,
    ) -> Result<references::ReferenceTarget, String> {
        let study = self.studies.items.get(study).ok_or("検討がありません")?;
        if !study.fixed.contains(target) {
            return Err("検討の固定対象ではありません".into());
        }
        let app = App {
            core: study.baseline.core(),
            ..Default::default()
        };
        app.resolve_target_reference(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bytes(value: &impl Serialize) -> Vec<u8> {
        rmp_serde::to_vec_named(value).unwrap()
    }
    pub(super) fn app() -> App {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        let mut section = sepika_core::section_shape::SectionShape::SteelH {
            root_r: Some(13.0),
            height: 500.0,
            width: 250.0,
            web_thick: 10.0,
            flange_thick: 16.0,
        }
        .to_section(SectionId(2), "比較用大梁".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        section.material = model.sections[1].material;
        model.sections.push(section);
        assert!(app.load_model(model));
        app.core.analysis_cfg.threads = 1;
        app
    }
    pub(super) fn assign(app: &mut App, section: u32) -> bool {
        let result = app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetElementSection {
                elem: ElemId(2),
                section: Some(SectionId(section)),
            }),
        );
        if result {
            app.core.scoped.staleness.mark_edited();
        }
        result
    }
    pub(super) fn wait(app: &mut App) {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while app.studies.running.is_some() {
            #[cfg(feature = "gui")]
            assert!(app
                .studies
                .running
                .as_ref()
                .unwrap()
                .worker
                .core
                .scoped
                .pending_unset_analysis
                .is_none());
            app.poll_study_calculation();
            assert!(std::time::Instant::now() < deadline, "計算が完了しない");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    #[cfg(feature = "gui")]
    #[test]
    fn workspace_search_and_study_headers_name_the_same_active_input_without_editing_it() {
        fn text(app: &mut App, surface: usize) -> String {
            let ctx = egui::Context::default();
            let mut rendered = String::new();
            for _ in 0..3 {
                let output = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(
                            egui::Pos2::ZERO,
                            egui::vec2(2600.0, 1800.0),
                        )),
                        ..Default::default()
                    },
                    |ui| match surface {
                        0 => app.workspace_panel(ui),
                        1 => app.study_window(ui.ctx()),
                        2 => {
                            app.open_search(ui);
                            app.search_ui(ui);
                        }
                        _ => crate::quantity_view::quantity_panel(ui, app),
                    },
                );
                rendered = output
                    .shapes
                    .iter()
                    .filter_map(|s| match &s.shape {
                        egui::Shape::Text(t) => Some(t.galley.text()),
                        _ => None,
                    })
                    .collect::<Vec<_>>()
                    .join("\n");
            }
            rendered
        }
        let mut app = app();
        let s = app.create_study("案表示".into(), vec![ElemId(2)]).unwrap();
        let p = app.create_comparison(s, "断面比較A".into()).unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        for (location, expected) in [
            (Location::Main, "本案"),
            (Location::Proposal(s, 0), "基準案（読取専用）"),
            (Location::Proposal(s, p), "比較案「断面比較A」"),
            (
                Location::History(s, 0),
                "基準案 の準備後入力・結果（読取専用）",
            ),
            (
                Location::StartedInput(s, 0),
                "基準案 の計算開始時入力（読取専用）",
            ),
        ] {
            app.switch_study(location).unwrap();
            app.ui.scoped.reference_snapshot = None;
            let model = bytes(&app.core.model);
            let results = bytes(&app.core.scoped.results);
            let generation = app.input_reference();
            let revision = app.core.scoped.undo.revision();
            let workspace = text(&mut app, 0);
            assert!(
                workspace.contains(&format!("{expected} · 編集世代")),
                "{workspace}"
            );
            assert!(
                workspace.contains(&format!("領域1 · {expected}")),
                "{workspace}"
            );
            assert_eq!(
                workspace.contains("属性・検索・Undo / Redo の対象: 本案"),
                location == Location::Main
            );
            app.studies.window_open = true;
            let study = text(&mut app, 1);
            assert!(
                study.contains(&format!("表示・編集先: {expected}")),
                "{study}"
            );
            let search = text(&mut app, 2);
            assert!(
                search.contains(&format!("検索元: {expected} / 領域1")),
                "{search}"
            );
            let quantity = text(&mut app, 3);
            assert!(
                quantity.contains(&format!(
                    "集計元: {expected} / 案 {} / 入力世代 {}",
                    generation.proposal, generation.generation
                )),
                "{quantity}"
            );
            assert_eq!(bytes(&app.core.model), model);
            assert_eq!(bytes(&app.core.scoped.results), results);
            assert_eq!(app.input_reference(), generation);
            assert_eq!(app.core.scoped.undo.revision(), revision);
        }
    }
    #[test]
    fn retained_result_views_apply_contract_input_and_panel_gates_without_changing_saved_evidence()
    {
        use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
        let mut app = app();
        let s = app
            .create_study("結果有効性".into(), vec![ElemId(2)])
            .unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        app.switch_study(Location::History(s, 0)).unwrap();
        let check = app.core.scoped.results.as_ref().unwrap().member_checks[0].clone();
        let display = references::DisplayConditions {
            position: Some(check.positions[0].xi),
            ..Default::default()
        };
        let original = app
            .recorded_target_result_reference(
                ResultInputKey::Design,
                references::ReferenceTarget::Member(check.elem),
                display.clone(),
            )
            .unwrap();
        app.select_displayed_result(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
        let extra = app
            .recorded_target_result_reference(
                ResultInputKey::Design,
                references::ReferenceTarget::Member(check.elem),
                display,
            )
            .unwrap();
        app.core.scoped.references.fixed_results.push(extra.clone());
        app.retain_study_view_references();
        assert_eq!(
            app.studies.items[s].runs[0]
                .result_view_references
                .evidence
                .len(),
            1
        );
        app.switch_study(Location::Main).unwrap();
        let valid = bytes(&app.saved_studies());
        let path = std::env::temp_dir().join(format!(
            "sepika-study-validity-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        for additional in [false, true] {
            for scenario in [
                "exact",
                "analysis-missing",
                "analysis-old",
                "analysis-future",
                "design-missing",
                "design-old",
                "design-future",
                "static-input-missing",
                "static-input-mismatch",
                "design-input-missing",
                "design-input-mismatch",
                "unsupported-panel",
            ] {
                app.restore_studies(rmp_serde::from_slice(&valid).unwrap())
                    .unwrap();
                let run = &mut app.studies.items[s].runs[0];
                let (input, bundle, last) = if additional {
                    let evidence = &mut run.result_view_references.evidence[0];
                    (
                        &mut evidence.input,
                        &mut evidence.bundle,
                        evidence.last_static,
                    )
                } else {
                    (
                        &mut run.prepared,
                        run.results.as_mut().unwrap(),
                        run.last_static,
                    )
                };
                let static_key = match last.unwrap() {
                    StaticKey::Case(key) => ResultInputKey::Static(key),
                    StaticKey::Combo(index) => {
                        ResultInputKey::Combo(bundle.combos[index].0.clone())
                    }
                };
                match scenario {
                    "analysis-missing" => bundle.analysis_contract_version = None,
                    "analysis-old" => {
                        bundle.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION - 1)
                    }
                    "analysis-future" => {
                        bundle.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION + 1)
                    }
                    "design-missing" => bundle.design_contract_version = None,
                    "design-old" => {
                        bundle.design_contract_version = Some(DESIGN_CONTRACT_VERSION - 1)
                    }
                    "design-future" => {
                        bundle.design_contract_version = Some(DESIGN_CONTRACT_VERSION + 1)
                    }
                    "static-input-missing" => {
                        bundle.input_records.retain(|(key, _)| *key != static_key)
                    }
                    "design-input-missing" => bundle
                        .input_records
                        .retain(|(key, _)| *key != ResultInputKey::Design),
                    "static-input-mismatch" => {
                        let mut other = App {
                            core: input.core(),
                            ..Default::default()
                        };
                        other.core.model.materials[0].young *= 0.9;
                        let different = other.result_input(&static_key);
                        bundle
                            .input_records
                            .iter_mut()
                            .find(|(key, _)| *key == static_key)
                            .unwrap()
                            .1 = different;
                    }
                    "design-input-mismatch" => {
                        let mut other = App {
                            core: input.core(),
                            ..Default::default()
                        };
                        other.core.scoped.results = Some(bundle.clone());
                        other.core.scoped.last_static = last;
                        other.core.analysis_cfg.rc_damage_control =
                            !other.core.analysis_cfg.rc_damage_control;
                        other.run_design_check();
                        let different = other
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .input_records
                            .iter()
                            .find(|(key, _)| *key == ResultInputKey::Design)
                            .unwrap()
                            .1
                            .clone();
                        let record = bundle
                            .input_records
                            .iter_mut()
                            .find(|(key, _)| *key == ResultInputKey::Design)
                            .unwrap();
                        assert!(record.1 != different, "異なる検定条件の生成入力");
                        record.1 = different;
                    }
                    "unsupported-panel" => {
                        let mut pipe = sepika_core::section_shape::SectionShape::SteelPipe {
                            outer_dia: 400.0,
                            thick: 12.0,
                        }
                        .to_section(SectionId(1), "未対応パネルの鋼管大梁".into());
                        pipe.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
                        pipe.material = input.model.sections[1].material;
                        input.model.sections[1] = pipe;
                    }
                    "exact" => {}
                    _ => unreachable!(),
                }
                let stored = bytes(&app.studies.items[s].runs[0]);
                app.save_project_to(path.clone());
                assert!(app.core.scoped.last_error.is_none());
                let mut loaded = App::default();
                loaded.open_project_from(path.clone());
                assert!(loaded.core.scoped.last_error.is_none());
                loaded.switch_study(Location::History(s, 0)).unwrap();
                let reference = if additional { &extra } else { &original };
                #[cfg(not(feature = "gui"))]
                let view;
                let visible = if additional {
                    #[cfg(feature = "gui")]
                    {
                        loaded.activate_study_result_reference(reference);
                        &loaded
                    }
                    #[cfg(not(feature = "gui"))]
                    {
                        view = loaded.study_result_view(reference).unwrap();
                        &view
                    }
                } else {
                    &loaded
                };
                if scenario == "exact" {
                    assert!(!visible.core.scoped.staleness.results_stale);
                    assert!(!visible.core.scoped.staleness.design_stale);
                    assert!(visible.require_selected_static_input().is_ok());
                    assert!(visible.current_design_results().is_some());
                    assert!(loaded.resolve_result_reference(reference).is_ok());
                } else {
                    assert!(
                        visible.current_design_results().is_none(),
                        "{additional}/{scenario}"
                    );
                    assert!(
                        visible.core.scoped.staleness.design_stale,
                        "{additional}/{scenario}"
                    );
                    if scenario.starts_with("design-") {
                        assert!(
                            visible.require_selected_static_input().is_ok(),
                            "{additional}/{scenario}"
                        );
                        assert!(!visible.core.scoped.staleness.results_stale);
                    } else {
                        assert!(
                            visible.core.scoped.staleness.results_stale,
                            "{additional}/{scenario}"
                        );
                        assert!(
                            visible.core.scoped.last_static.is_none(),
                            "{additional}/{scenario}"
                        );
                        assert!(visible
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .member_forces
                            .is_empty());
                        #[cfg(feature = "gui")]
                        if !additional || std::ptr::eq(visible, &loaded) {
                            assert!(visible.ui.scoped.nav.focus_result.is_none());
                            assert!(visible.active_viewport().static_key.is_none());
                            assert!(visible.active_viewport().static_unavailable);
                        }
                        if scenario == "unsupported-panel" {
                            assert!(visible
                                .core
                                .scoped
                                .last_notice
                                .as_ref()
                                .is_some_and(|n| n.contains("標準パネル")));
                        } else {
                            assert!(visible.core.scoped.result_contract_notice.is_some());
                        }
                    }
                    assert!(
                        loaded.resolve_result_reference(reference).is_err(),
                        "{additional}/{scenario}"
                    );
                }
                assert_eq!(
                    bytes(&loaded.studies.items[s].runs[0]),
                    stored,
                    "{additional}/{scenario}"
                );
                loaded.save_project_to(path.clone());
                assert!(loaded.core.scoped.last_error.is_none());
                let mut restored = App::default();
                restored.open_project_from(path.clone());
                assert_eq!(
                    bytes(&restored.studies.items[s].runs[0]),
                    stored,
                    "{additional}/{scenario}"
                );
            }
        }
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn quantity_only_study_roundtrip_keeps_fixed_source_without_analysis() {
        let mut app = app();
        let s = app.create_study("数量確認".into(), Vec::new()).unwrap();
        app.switch_study(Location::Proposal(s, 0)).unwrap();
        let references::EvidenceReference::Quantity(quantity) = app.quantity_evidence_reference()
        else {
            panic!()
        };
        app.save_study_quantity_reference(*quantity.clone())
            .unwrap();
        let saved = bytes(&app.saved_studies());
        let mut loaded = App::default();
        loaded
            .restore_studies(rmp_serde::from_slice(&saved).unwrap())
            .unwrap();
        assert_eq!(loaded.studies.items[s].proposals.len(), 1);
        assert!(loaded.studies.items[s].runs.is_empty());
        assert_eq!(
            bytes(&loaded.studies.items[s].quantity_evidence[0]),
            bytes(&quantity)
        );
        loaded.switch_study(Location::Proposal(s, 0)).unwrap();
        assert_eq!(loaded.input_reference(), quantity.source);
        assert!(loaded.study_read_only());
    }
    #[test]
    fn proposals_isolate_input_undo_and_incomplete_drafts() {
        let mut app = app();
        let main = bytes(&app.core.model);
        let s = app
            .create_study("梁断面の検討".into(), vec![ElemId(2)])
            .unwrap();
        let fixed = app.studies.items[s].fixed[0].clone();
        assert_eq!(
            app.resolve_study_fixed_target(s, &fixed).unwrap(),
            references::ReferenceTarget::Member(ElemId(2))
        );
        let a = app.create_comparison(s, "案A".into()).unwrap();
        let b = app.create_comparison(s, "案B".into()).unwrap();
        app.switch_study(Location::Proposal(s, a)).unwrap();
        app.ui.scoped.node_edit = vec![["-".into(), "".into(), "".into()]];
        assert!(assign(&mut app, 2));
        assert!(app.core.scoped.undo.can_undo());
        assert!(!app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetNodeCoord {
                node: NodeId(0),
                coord: [20., 0., 0.]
            })
        ));
        assert!(!app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetElementSection {
                elem: ElemId(0),
                section: Some(SectionId(2))
            })
        ));
        assert!(!assign(&mut app, 0));
        app.switch_study(Location::Proposal(s, b)).unwrap();
        assert_eq!(bytes(&app.core.model), main);
        assert!(!app.core.scoped.undo.can_undo());
        app.switch_study(Location::Proposal(s, 0)).unwrap();
        assert!(!assign(&mut app, 2));
        assert_eq!(bytes(&app.core.model), main);
        app.switch_study(Location::Proposal(s, a)).unwrap();
        assert_eq!(app.ui.scoped.node_edit[0][0], "-");
        app.core.scoped.undo.undo(&mut app.core.model);
        assert_eq!(bytes(&app.core.model), main);
        app.core.scoped.undo.redo(&mut app.core.model);
        assert_eq!(app.core.model.elements[2].section, Some(SectionId(2)));
        app.switch_study(Location::Main).unwrap();
        assert_eq!(bytes(&app.core.model), main);
        assert!(!app.core.scoped.undo.can_undo());
    }
    #[test]
    fn restored_studies_reject_steel_walls_in_proposals_and_run_models() {
        let mut app = app();
        let study = app.create_study("検討".into(), vec![ElemId(2)]).unwrap();
        app.start_study_calculation(study, 0).unwrap();
        wait(&mut app);

        let mut steel = super::super::wall_material_tests::rc_wall_model();
        steel.materials[0].category = sepika_core::model::MaterialCategory::Steel;
        for target in ["proposal", "input", "prepared"] {
            let mut saved = app.saved_studies();
            let study = &mut saved.items[study];
            let invalid = match target {
                "proposal" => &mut study.proposals[0].1.model,
                "input" => &mut study.runs[0].input.model,
                _ => &mut study.runs[0].prepared.model,
            };
            *invalid = steel.clone();
            let mut reopened = App::default();
            let error = reopened.restore_studies(saved).unwrap_err();
            assert!(error.contains("鋼板壁版 ID 0"), "{target}: {error}");
            assert!(reopened.studies.items.is_empty());
        }
    }

    #[test]
    fn ovika_save_and_read_check_the_same_study_editing_inputs() {
        use sepika_core::model::FrameSectionUse;
        let mut app = app();
        let study = app
            .create_study("梁断面の検討".into(), vec![ElemId(2)])
            .unwrap();
        let proposal = app.create_comparison(study, "案A".into()).unwrap();
        let path = crate::app::tests::test_tmp().join("2042-invalid-proposal.ovika");
        let invalid_path = path.with_file_name("2042-import-invalid-proposal.ovika");
        let main = bytes(&app.core.model);
        app.switch_study(Location::Proposal(study, proposal))
            .unwrap();
        assert!(assign(&mut app, 2));
        app.save_project_to(path.clone());
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let file = std::fs::read(&path).unwrap();
        let mut valid = App::default();
        valid.open_project_from(path.clone());
        valid
            .switch_study(Location::Proposal(study, proposal))
            .unwrap();
        assert_eq!(bytes(&valid.core.model), bytes(&app.core.model));
        for (baseline, usage, reason) in [
            (false, None, "用途が未指定"),
            (false, Some(FrameSectionUse::Beam), "一致しません"),
            (true, None, "用途が未指定"),
            (true, Some(FrameSectionUse::Beam), "一致しません"),
        ] {
            let section = if baseline {
                &mut app.studies.items[study].baseline.model.sections[1]
            } else {
                &mut app.core.model.sections[2]
            };
            section.frame_use = usage;
            let input = bytes(&app.core.model);
            let revision = app.core.scoped.undo.revision();
            app.save_project_to(path.clone());
            let save_error = app.core.scoped.last_error.as_deref().unwrap().to_owned();
            assert_eq!(std::fs::read(&path).unwrap(), file);
            assert_eq!(app.studies.active, Location::Proposal(study, proposal));
            assert_eq!(app.core.scoped.undo.revision(), revision);
            assert!(app.core.scoped.undo.can_undo());
            assert_eq!(bytes(&app.core.model), input);

            let payload = rmp_serde::to_vec_named(&app.saved_studies()).unwrap();
            sepika_io::ovika::save_ovika(
                &invalid_path,
                &valid.studies.main.as_ref().unwrap().core.model,
                sepika_io::ovika::OvikaExtras {
                    studies: Some(&payload),
                    ..Default::default()
                },
            )
            .unwrap();
            let mut opened = App::default();
            opened.open_project_from(invalid_path.clone());
            assert_eq!(bytes(&opened.core.model), main);
            assert!(opened.studies.items.is_empty());
            let error = opened.core.scoped.last_error.as_deref().unwrap();
            assert!(
                error.contains("梁断面の検討")
                    && error.contains(if baseline { "基準入力" } else { "案A" })
                    && error.contains(reason),
                "{error}"
            );
            assert!(
                save_error.contains(error.split_once("検討「").map(|(_, tail)| tail).unwrap()),
                "{save_error}"
            );
            app.studies.items[study].baseline.model.sections[1].frame_use =
                Some(FrameSectionUse::Girder);
            app.core.model.sections[2].frame_use = Some(FrameSectionUse::Girder);
        }
        std::fs::remove_file(path).unwrap();
        std::fs::remove_file(invalid_path).unwrap();
    }

    #[test]
    fn live_study_history_keeps_the_frame_analysis_of_its_prepared_input() {
        use sepika_core::model::{AnalysisKind, ForceRegime};
        use sepika_element::factory::FrameAnalysisMethod;

        let mut app = app();
        let s = app.create_study("検討".into(), vec![ElemId(2)]).unwrap();
        let a = app.create_comparison(s, "案A".into()).unwrap();
        let b = app.create_comparison(s, "案B".into()).unwrap();
        let decision = |app: &App| {
            app.prepared_frame_analysis()
                .unwrap()
                .decision(ElemId(2), Some(AnalysisKind::Incremental))
                .unwrap()
                .as_ref()
                .unwrap()
                .method
        };
        for (r, (regime, method)) in [
            (
                ForceRegime::ConcentratedSpring,
                FrameAnalysisMethod::ConcentratedSpring,
            ),
            (ForceRegime::Fiber, FrameAnalysisMethod::Fiber),
        ]
        .into_iter()
        .enumerate()
        {
            app.switch_study(Location::Proposal(s, a)).unwrap();
            app.core.model.elements[2].force_regime = regime;
            app.core.scoped.staleness.mark_edited();
            app.start_study_calculation(s, a).unwrap();
            wait(&mut app);
            app.switch_study(Location::StartedInput(s, r)).unwrap();
            assert!(app.prepared_frame_analysis().is_err());
            app.switch_study(Location::History(s, r)).unwrap();
            assert_eq!(decision(&app), method);
        }
        app.switch_study(Location::Proposal(s, b)).unwrap();
        assert!(app.prepared_frame_analysis().is_err());
        app.switch_study(Location::History(s, 0)).unwrap();
        assert_eq!(decision(&app), FrameAnalysisMethod::ConcentratedSpring);

        let mut reopened = App::default();
        let saved = rmp_serde::from_slice(&bytes(&app.saved_studies())).unwrap();
        reopened.restore_studies(saved).unwrap();
        reopened.switch_study(Location::History(s, 0)).unwrap();
        assert!(reopened.core.scoped.preparation.is_some());
        assert!(reopened.core.scoped.results.is_some());
        assert!(reopened.prepared_frame_analysis().is_err());
    }

    #[test]
    fn live_study_history_keeps_its_worker_preparation_failure() {
        let mut app = app();
        let s = app.create_study("検討".into(), vec![ElemId(2)]).unwrap();
        let p = app.create_comparison(s, "案A".into()).unwrap();
        app.switch_study(Location::Proposal(s, p)).unwrap();
        let member = &mut app.core.model.elements[2];
        member.nodes[1] = member.nodes[0];
        app.core.scoped.staleness.mark_edited();
        app.start_study_calculation(s, p).unwrap();
        wait(&mut app);
        let reason = app.studies.items[s].runs[0].error.clone().unwrap();
        assert!(reason.contains("部材"), "{reason}");
        app.switch_study(Location::StartedInput(s, 0)).unwrap();
        assert_ne!(app.prepared_frame_analysis().err(), Some(reason.as_str()));
        app.switch_study(Location::History(s, 0)).unwrap();
        assert_eq!(app.prepared_frame_analysis().err(), Some(reason.as_str()));
        let mut reopened = App::default();
        let saved = rmp_serde::from_slice(&bytes(&app.saved_studies())).unwrap();
        reopened.restore_studies(saved).unwrap();
        reopened.switch_study(Location::History(s, 0)).unwrap();
        assert_ne!(
            reopened.prepared_frame_analysis().err(),
            Some(reason.as_str())
        );
    }

    #[test]
    fn persisted_study_restores_the_run_with_unversioned_preparation_hidden() {
        use sepika_io::ovika::{save_ovika, OvikaExtras};
        let mut app = app();
        let study = app.create_study("検討".into(), vec![ElemId(2)]).unwrap();
        app.start_study_calculation(study, 0).unwrap();
        wait(&mut app);
        app.switch_study(Location::History(study, 0)).unwrap();
        assert!(app.core.scoped.preparation.is_some());
        assert!(!app.core.scoped.staleness.preparation_stale);
        app.switch_study(Location::Main).unwrap();

        let start_input = &app.studies.items[study].runs[0].input.model;
        let mut saved = serde_json::to_value(app.saved_studies()).unwrap();
        let old_preparation = saved["items"][study]["runs"][0]["preparation"]
            .as_object_mut()
            .unwrap();
        assert!(old_preparation
            .remove("analysis_contract_version")
            .is_some());
        let studies = rmp_serde::to_vec_named(&saved).unwrap();
        let path = std::env::temp_dir().join(format!(
            "old-study-preparation-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        save_ovika(
            &path,
            &app.core.model,
            OvikaExtras {
                studies: Some(&studies),
                ..Default::default()
            },
        )
        .unwrap();

        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(
            loaded.core.scoped.last_error.is_none(),
            "{:?}",
            loaded.core.scoped.last_error
        );
        let run = &loaded.studies.items[study].runs[0];
        assert!(run.input.model.eq_ignoring_dofmap(start_input));
        loaded.switch_study(Location::History(study, 0)).unwrap();
        assert!(loaded.core.scoped.preparation.is_none());
        assert!(loaded.core.scoped.staleness.preparation_stale);
    }

    #[test]
    fn calculation_retains_start_input_after_edit_and_roundtrip_resolves_history() {
        let mut app = app();
        let main = bytes(&app.core.model);
        let s = app.create_study("検討".into(), vec![ElemId(2)]).unwrap();
        let p = app.create_comparison(s, "案A".into()).unwrap();
        app.switch_study(Location::Proposal(s, p)).unwrap();
        assert!(assign(&mut app, 2));
        let changed = bytes(&app.core.model);
        app.start_study_calculation(s, p).unwrap();
        assert!(app
            .start_study_calculation(s, 0)
            .unwrap_err()
            .contains("実行中"));
        assert!(assign(&mut app, 1));
        let revised = bytes(&app.core.model);
        app.switch_study(Location::Main).unwrap();
        assert_eq!(bytes(&app.core.model), main);
        wait(&mut app);
        let run = &app.studies.items[s].runs[0];
        assert_eq!(bytes(&run.input.model), changed);
        assert!(
            run.results.as_ref().is_some_and(|b| !b.statics.is_empty()),
            "{:?}",
            run.error
        );
        assert_eq!(run.prepared.model.elements.len(), 3);
        assert_eq!(run.input.model.elements[2].section, Some(SectionId(2)));
        assert!(app.delete_comparison(s, p).is_err());
        app.switch_study(Location::StartedInput(s, 0)).unwrap();
        assert_eq!(bytes(&app.core.model), changed);
        assert!(app.core.scoped.results.is_none());
        assert!(!assign(&mut app, 1));
        app.switch_study(Location::History(s, 0)).unwrap();
        assert!(!assign(&mut app, 1));
        let key = ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0)));
        let target = app
            .target_reference(references::ReferenceTarget::Member(ElemId(2)))
            .unwrap();
        let reference = app
            .result_reference(target, key, references::DisplayConditions::default())
            .unwrap();
        assert!(app.resolve_result_reference(&reference).is_ok());
        app.switch_study(Location::Proposal(s, p)).unwrap();
        assert_eq!(bytes(&app.core.model), revised);
        let before = bytes(&app.saved_studies());
        let path =
            std::env::temp_dir().join(format!("sepika-study-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        assert_eq!(app.studies.active, Location::Proposal(s, p));
        assert!(!app.project_unsaved());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        assert!(
            loaded.core.scoped.last_error.is_none(),
            "{:?}",
            loaded.core.scoped.last_error
        );
        assert_eq!(bytes(&loaded.core.model), main);
        assert_eq!(bytes(&loaded.saved_studies()), before);
        assert!(loaded.resolve_result_reference(&reference).is_ok());
        assert!(loaded
            .resolve_study_fixed_target(s, &loaded.studies.items[s].fixed[0])
            .is_ok());
        loaded.switch_study(Location::History(s, 0)).unwrap();
        assert!(loaded.resolve_result_reference(&reference).is_ok());
        loaded.start_study_calculation(s, 0).unwrap();
        wait(&mut loaded);
        assert_eq!(loaded.studies.items[s].runs.len(), 2);
        assert_eq!(
            loaded.studies.items[s].runs[0]
                .input
                .model
                .load_cases
                .iter()
                .map(|c| c.id)
                .collect::<Vec<_>>(),
            loaded.studies.items[s].runs[1]
                .input
                .model
                .load_cases
                .iter()
                .map(|c| c.id)
                .collect::<Vec<_>>()
        );
        assert_ne!(
            loaded.studies.items[s].runs[0].quantity_csv,
            loaded.studies.items[s].runs[1].quantity_csv
        );
        let larger = &loaded.studies.items[s].runs[0];
        let baseline = &loaded.studies.items[s].runs[1];
        assert_eq!(
            bytes(&larger.input.settings.analysis_cfg),
            bytes(&baseline.input.settings.analysis_cfg)
        );
        assert_eq!(
            bytes(&larger.input.model.combinations),
            bytes(&baseline.input.model.combinations)
        );
        let larger_weight: f64 = larger
            .prepared
            .model
            .stories
            .iter()
            .filter_map(|s| s.seismic_weight)
            .sum();
        let baseline_weight: f64 = baseline
            .prepared
            .model
            .stories
            .iter()
            .filter_map(|s| s.seismic_weight)
            .sum();
        assert!(
            larger_weight > baseline_weight,
            "大断面 {larger_weight} N / 基準 {baseline_weight} N"
        );
        assert_ne!(
            bytes(
                &larger
                    .prepared
                    .model
                    .stories
                    .iter()
                    .map(|s| &s.dynamic_mass)
                    .collect::<Vec<_>>()
            ),
            bytes(
                &baseline
                    .prepared
                    .model
                    .stories
                    .iter()
                    .map(|s| &s.dynamic_mass)
                    .collect::<Vec<_>>()
            )
        );
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn failed_save_preserves_current_proposal_and_dirty_and_running_is_not_restored() {
        let mut app = app();
        let s = app.create_study("確認".into(), vec![]).unwrap();
        assert_eq!(app.studies.items[s].proposals.len(), 1);
        let p = app.create_comparison(s, "削除可能".into()).unwrap();
        app.delete_comparison(s, p).unwrap();
        app.switch_study(Location::Proposal(s, 0)).unwrap();
        let baseline = bytes(&app.core.model);
        app.save_project_to(
            std::env::temp_dir()
                .join(uuid::Uuid::new_v4().to_string())
                .join("absent.ovika"),
        );
        assert!(app.core.scoped.last_error.is_some());
        assert!(app.project_unsaved());
        assert_eq!(app.studies.active, Location::Proposal(s, 0));
        assert_eq!(bytes(&app.core.model), baseline);
        app.start_study_calculation(s, 0).unwrap();
        let saved = app.saved_studies();
        let mut restored = App::default();
        restored.restore_studies(saved).unwrap();
        assert!(restored.studies.running.is_none());
        assert!(restored.studies.items[s].runs.is_empty());
        wait(&mut app);
    }
    #[cfg(feature = "gui")]
    #[test]
    fn unset_regions_require_confirmation_on_calculation_copy_and_save_prompt_survives_switch() {
        let mut app = app();
        let mut bottom = app.core.model.elements[2].clone();
        bottom.id = ElemId(3);
        bottom.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
        app.core.model.elements.push(bottom);
        app.core.model.rebuild_assignment_regions().unwrap();
        assert!(!app.core.model.unset_plate_assignment_regions().1.is_empty());
        let s = app
            .create_study("未設定の確認".into(), vec![ElemId(2)])
            .unwrap();
        let baseline = bytes(&app.studies.items[s].baseline.model);
        app.start_study_calculation(s, 0).unwrap();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while app.studies.running.as_ref().unwrap().preparing.is_some() {
            app.poll_study_calculation();
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let worker = &app.studies.running.as_ref().unwrap().worker;
        assert!(worker.core.scoped.pending_unset_analysis.is_some());
        assert!(worker.core.scoped.job.is_none());
        assert!(!app.poll_study_calculation());
        app.switch_study(Location::Proposal(s, 0)).unwrap();
        let path = std::env::temp_dir().join("study-pending-confirm.ovika");
        app.core.scoped.pending_save_recording = Some((path.clone(), 513));
        app.switch_study(Location::Main).unwrap();
        assert_eq!(
            app.core.scoped.pending_save_recording.as_ref().unwrap().0,
            path
        );
        app.switch_study(Location::Proposal(s, 0)).unwrap();
        app.resolve_pending_save_recording(None);
        assert!(app.core.scoped.pending_save_recording.is_none());
        assert!(app.project_unsaved());
        app.resume_study_calculation();
        wait(&mut app);
        assert_eq!(bytes(&app.studies.items[s].baseline.model), baseline);
        assert!(app.studies.items[s].runs[0].results.is_some());
        assert!(app.studies.items[s].runs[0]
            .preparation
            .as_ref()
            .unwrap()
            .has_unset_regions());
    }
    #[cfg(feature = "gui")]
    #[test]
    fn historical_design_frames_are_silent_and_quantity_browsing_and_copy_remain_enabled() {
        fn frame(ctx: &egui::Context, app: &mut App, events: Vec<egui::Event>) -> egui::FullOutput {
            ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(2200.0, 2000.0),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| app.design_tab_panel(ui),
            )
        }
        fn click(
            ctx: &egui::Context,
            app: &mut App,
            output: &egui::FullOutput,
            label: &str,
        ) -> egui::FullOutput {
            let pos = output
                .shapes
                .iter()
                .find_map(|s| match &s.shape {
                    egui::Shape::Text(t) if t.galley.text() == label => {
                        Some(t.visual_bounding_rect().center())
                    }
                    _ => None,
                })
                .unwrap_or_else(|| panic!("操作が見つからない: {label}"));
            let mut out = None;
            for pressed in [true, false] {
                out = Some(frame(
                    ctx,
                    app,
                    vec![
                        egui::Event::PointerMoved(pos),
                        egui::Event::PointerButton {
                            pos,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: Default::default(),
                        },
                    ],
                ));
            }
            out.unwrap()
        }
        let mut app = app();
        let s = app.create_study("閲覧".into(), vec![ElemId(2)]).unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        app.switch_study(Location::History(s, 0)).unwrap();
        let before = bytes(&app.core.model);
        let cfg = bytes(&app.core.analysis_cfg);
        let log = app.core.log.entries.len();
        let generation = app.input_reference();
        let ctx = egui::Context::default();
        for _ in 0..3 {
            frame(&ctx, &mut app, vec![]);
        }
        assert_eq!(app.core.log.entries.len(), log);
        assert!(app.core.scoped.last_error.is_none());
        assert_eq!(app.input_reference(), generation);
        app.ui.view.design_view = DesignView::Quantities;
        let output = frame(&ctx, &mut app, vec![]);
        click(&ctx, &mut app, &output, "明細");
        assert_eq!(
            app.ui.view.quantity_view.grouping,
            crate::quantity_view::QuantityGrouping::Detail
        );
        let output = frame(&ctx, &mut app, vec![]);
        let copied = click(&ctx, &mut app, &output, "📋 クリップボードへコピー");
        assert!(copied.platform_output.commands.iter().any(|c|matches!(c,egui::OutputCommand::CopyText(text) if text==&crate::summary::build_quantity_csv(&app.core.model))));
        assert_eq!(bytes(&app.core.model), before);
        assert_eq!(bytes(&app.core.analysis_cfg), cfg);
        assert_eq!(app.core.log.entries.len(), log);
        assert_eq!(app.input_reference(), generation);
        let mut changed = app.core.analysis_cfg;
        changed.threads += 1;
        assert!(!app.commit_analysis_settings(changed));
        assert_eq!(bytes(&app.core.analysis_cfg), cfg);
    }
    #[cfg(feature = "gui")]
    #[test]
    fn annotations_on_both_retained_input_views_survive_switch_save_and_reload_without_mutating_evidence(
    ) {
        let mut app = app();
        let s = app
            .create_study("参照の保持".into(), vec![ElemId(2)])
            .unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        let input = bytes(&app.studies.items[s].runs[0].input);
        let prepared = bytes(&app.studies.items[s].runs[0].prepared);
        let results = bytes(&app.studies.items[s].runs[0].results);
        app.switch_study(Location::History(s, 0)).unwrap();
        app.select_member(ElemId(2));
        app.freeze_selected_references().unwrap();
        let target = app.core.scoped.references.fixed[0].clone();
        let result = app
            .result_reference(
                target.clone(),
                ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        app.core
            .scoped
            .references
            .fixed_results
            .push(result.clone());
        app.core.scoped.staleness.mark_non_calc_edited();
        app.switch_study(Location::Main).unwrap();
        assert!(app.project_unsaved());
        app.switch_study(Location::History(s, 0)).unwrap();
        assert_eq!(app.core.scoped.references.fixed, vec![target.clone()]);
        assert_eq!(
            app.core.scoped.references.fixed_results,
            vec![result.clone()]
        );
        let path = std::env::temp_dir().join(format!(
            "sepika-study-annotations-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        assert!(!app.project_unsaved());
        assert_eq!(
            app.core.scoped.references.fixed_results,
            vec![result.clone()]
        );
        let mut first = App::default();
        first.open_project_from(path.clone());
        first
            .show_reference(&target, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(first.studies.active, Location::History(s, 0));
        assert!(first.resolve_result_reference(&result).is_ok());
        app.switch_study(Location::StartedInput(s, 0)).unwrap();
        app.select_member(ElemId(2));
        app.freeze_selected_references().unwrap();
        let raw = app.core.scoped.references.fixed[0].clone();
        app.switch_study(Location::Main).unwrap();
        assert!(app.project_unsaved());
        app.switch_study(Location::StartedInput(s, 0)).unwrap();
        assert_eq!(app.core.scoped.references.fixed, vec![raw.clone()]);
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        assert!(!app.project_unsaved());
        assert_eq!(app.core.scoped.references.fixed, vec![raw.clone()]);
        let run = &app.studies.items[s].runs[0];
        assert_eq!(bytes(&run.input), input);
        assert_eq!(bytes(&run.prepared), prepared);
        assert_eq!(bytes(&run.results), results);
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        assert!(loaded.core.scoped.last_error.is_none());
        loaded.switch_study(Location::StartedInput(s, 0)).unwrap();
        loaded
            .show_reference(&raw, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(loaded.studies.active, Location::StartedInput(s, 0));
        assert!(loaded.resolve_target_reference(&raw).is_ok());
        loaded
            .show_result_reference(&result, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(loaded.studies.active, Location::History(s, 0));
        assert_eq!(
            loaded.core.scoped.references.fixed_results,
            vec![result.clone()]
        );
        assert!(loaded.resolve_result_reference(&result).is_ok());
        let run = &loaded.studies.items[s].runs[0];
        assert_eq!(bytes(&run.input), input);
        assert_eq!(bytes(&run.prepared), prepared);
        assert_eq!(bytes(&run.results), results);
        std::fs::remove_file(path).unwrap();
    }
    #[cfg(feature = "gui")]
    #[test]
    fn all_preparation_warnings_and_diagnostics_survive_completion_roundtrip_and_history_display() {
        let mut app = app();
        let mut pipe = sepika_core::section_shape::SectionShape::SteelPipe {
            outer_dia: 400.0,
            thick: 12.0,
        }
        .to_section(SectionId(1), "鋼管大梁".into());
        pipe.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        pipe.material = app.core.model.sections[1].material;
        app.core.model.sections[1] = pipe;
        app.core.model.panel_zone = sepika_core::model::PanelZoneMode::Model;
        app.core
            .model
            .load_cases
            .push(sepika_core::model::LoadCase {
                id: LoadCaseId(2),
                name: "未設定の風荷重".into(),
                kind: sepika_core::model::LoadCaseKind::Wind,
                origin: Default::default(),
                nodal: Vec::new(),
                member: Vec::new(),
            });
        app.core
            .model
            .combinations
            .push(sepika_core::model::LoadCombination {
                name: "空水平力の診断".into(),
                terms: vec![(LoadCaseId(2), 1.0)],
            });
        let s = app
            .create_study("複数警告の確認".into(), vec![ElemId(2)])
            .unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        let run = &app.studies.items[s].runs[0];
        let warnings = run
            .log
            .iter()
            .filter(|e| {
                e.level == LogLevel::Notice
                    && e.message.contains("パネルせん断変形をモデル化できません")
            })
            .map(|e| e.message.clone())
            .collect::<Vec<_>>();
        assert!(
            warnings.len() >= 2,
            "保持したログ: {:?}",
            run.log.iter().map(|e| &e.message).collect::<Vec<_>>()
        );
        assert!(warnings.iter().any(|m| m.contains("接合部 ID 2")));
        assert!(warnings.iter().any(|m| m.contains("接合部 ID 3")));
        let log = bytes(&run.log);
        let diagnostics = bytes(&run.diagnostics);
        assert!(run
            .diagnostics
            .iter()
            .any(|d| d.severity == DiagSeverity::Warning && d.message.contains("未設定の風荷重")));
        let path = std::env::temp_dir().join(format!(
            "sepika-study-warnings-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.switch_study(Location::History(s, 0)).unwrap();
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        assert!(loaded.core.scoped.last_error.is_none());
        assert_eq!(bytes(&loaded.studies.items[s].runs[0].log), log);
        assert_eq!(
            bytes(&loaded.studies.items[s].runs[0].diagnostics),
            diagnostics
        );
        loaded.switch_study(Location::History(s, 0)).unwrap();
        assert_eq!(bytes(&loaded.core.log.entries), log);
        assert_eq!(bytes(&loaded.core.scoped.diagnostics), diagnostics);
        assert!(!loaded.core.scoped.staleness.diagnostics_stale);
        let ctx = egui::Context::default();
        let output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 4000.0),
                )),
                ..Default::default()
            },
            |ui| loaded.core.log.show(ui),
        );
        let rendered = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.text()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        for warning in warnings {
            assert!(rendered.contains(&warning), "表示されない警告: {warning}");
        }
        std::fs::remove_file(path).unwrap();
    }
    #[cfg(feature = "gui")]
    #[test]
    fn saved_design_references_retain_only_their_recomputed_evidence_across_selection_save_and_reload(
    ) {
        fn assert_popup(app: &App, reference: &references::ResultReference) {
            let Some(Location::History(s, r)) = app.study_result_location(reference) else {
                panic!("参照根拠がない")
            };
            let (input, bundle, _) = app.studies.items[s].runs[r]
                .referenced_result(reference)
                .unwrap();
            let before = bytes(&app.core.scoped.results);
            let generation = app.input_reference();
            let evidence = bytes(&app.studies.items[s].runs[r]);
            let popup = app.recorded_result_input(reference).unwrap();
            assert_eq!(bytes(&popup.model), bytes(&input.model));
            assert_eq!(
                bytes(&app.result_input_snapshot(reference).unwrap()),
                bytes(&input.model)
            );
            match popup.settings {
                references::RecordedSettings::Design {
                    short_term,
                    rc_damage_control,
                    bond_method,
                    qd_method,
                    source,
                } => {
                    assert_eq!(short_term, input.settings.design_term == LoadTerm::Short);
                    assert_eq!(
                        rc_damage_control,
                        input.settings.analysis_cfg.rc_damage_control
                    );
                    assert_eq!(bond_method, input.settings.analysis_cfg.bond_method);
                    assert_eq!(qd_method, input.settings.analysis_cfg.qd_method);
                    assert_eq!(source.map(|(key, _)| key), bundle.design_source);
                }
                _ => panic!("検定条件ではない"),
            }
            assert_eq!(bytes(&app.core.scoped.results), before);
            assert_eq!(app.input_reference(), generation);
            assert_eq!(bytes(&app.studies.items[s].runs[r]), evidence);
        }
        let mut app = app();
        let s = app
            .create_study("検定参照".into(), vec![ElemId(2)])
            .unwrap();
        app.start_study_calculation(s, 0).unwrap();
        wait(&mut app);
        let original = bytes(&app.studies.items[s].runs[0].results);
        app.switch_study(Location::History(s, 0)).unwrap();
        let key = StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)));
        app.select_member(ElemId(2));
        app.freeze_selected_references().unwrap();
        let original_reference = app
            .result_reference(
                app.core.scoped.references.fixed[0].clone(),
                ResultInputKey::Design,
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        app.core
            .scoped
            .references
            .fixed_results
            .push(original_reference.clone());
        app.core.scoped.staleness.mark_non_calc_edited();
        app.retain_study_view_references();
        let mut saved = vec![original_reference];
        for _ in 0..2 {
            app.select_displayed_result(key);
            app.select_member(ElemId(2));
            app.freeze_selected_references().unwrap();
            let target = app.core.scoped.references.fixed[0].clone();
            let reference = app
                .result_reference(
                    target,
                    ResultInputKey::Design,
                    app.current_display_conditions().unwrap(),
                )
                .unwrap();
            app.core
                .scoped
                .references
                .fixed_results
                .push(reference.clone());
            app.core.scoped.staleness.mark_non_calc_edited();
            app.retain_study_view_references();
            saved.push(reference);
        }
        let static_reference = app
            .result_reference(
                app.core.scoped.references.fixed[0].clone(),
                ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        app.core
            .scoped
            .references
            .fixed_results
            .push(static_reference.clone());
        app.core.scoped.staleness.mark_non_calc_edited();
        app.retain_study_view_references();
        assert_ne!(saved[0].run, saved[1].run);
        assert_eq!(
            app.studies.items[s].runs[0]
                .result_view_references
                .evidence
                .len(),
            2
        );
        assert!(app.resolve_result_reference(&saved[0]).is_ok());
        app.switch_study(Location::Main).unwrap();
        for reference in &saved {
            assert_popup(&app, reference);
        }
        app.switch_study(Location::History(s, 0)).unwrap();
        for reference in [&saved[0], &saved[1], &saved[0], &saved[2]] {
            assert_popup(&app, reference);
            assert!(app.resolve_result_reference(reference).is_ok());
            app.show_result_reference(reference, references::ReferenceView::Table, true)
                .unwrap();
            assert_eq!(
                app.selected_design_source(),
                app.core.scoped.results.as_ref().unwrap().design_source
            );
            assert_eq!(app.ui.scoped.nav.focus_result, app.core.scoped.last_static);
            assert_eq!(
                app.active_viewport().static_key,
                app.core.scoped.last_static
            );
            assert!(app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .reference_runs
                .iter()
                .any(|(key, id)| *key == ResultInputKey::Design && *id == reference.run));
        }
        app.show_result_reference(&static_reference, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(app.core.scoped.last_static, Some(key));
        assert_eq!(app.ui.scoped.nav.focus_result, Some(key));
        assert_eq!(app.active_viewport().static_key, Some(key));
        app.show_result_reference(&saved[0], references::ReferenceView::Table, true)
            .unwrap();
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .reference_runs
            .iter()
            .any(|(key, id)| *key == ResultInputKey::Design && *id == saved[0].run));
        app.select_displayed_result(key);
        let path = std::env::temp_dir().join(format!(
            "sepika-study-design-reference-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        assert!(!app.project_unsaved());
        assert_eq!(
            app.studies.items[s].runs[0]
                .result_view_references
                .evidence
                .len(),
            2
        );
        assert_eq!(bytes(&app.studies.items[s].runs[0].results), original);
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        assert!(loaded.core.scoped.last_error.is_none());
        assert_eq!(
            loaded.studies.items[s].runs[0]
                .result_view_references
                .evidence
                .len(),
            2
        );
        for reference in [&saved[0], &saved[1], &saved[0], &saved[2]] {
            assert_popup(&loaded, reference);
            assert!(loaded.resolve_result_reference(reference).is_ok());
            loaded
                .show_result_reference(reference, references::ReferenceView::Table, true)
                .unwrap();
            assert_eq!(
                loaded.selected_design_source(),
                loaded.core.scoped.results.as_ref().unwrap().design_source
            );
            assert_eq!(
                loaded.ui.scoped.nav.focus_result,
                loaded.core.scoped.last_static
            );
            assert_eq!(
                loaded.active_viewport().static_key,
                loaded.core.scoped.last_static
            );
            assert!(loaded
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .reference_runs
                .iter()
                .any(|(key, id)| *key == ResultInputKey::Design && *id == reference.run));
            let (source, input) = loaded
                .calculation_snapshot(&ResultInputKey::Design)
                .unwrap();
            assert_eq!(source, reference.source);
            assert_eq!(bytes(&input), bytes(&loaded.core.model));
        }
        loaded
            .show_result_reference(&static_reference, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(loaded.core.scoped.last_static, Some(key));
        assert_eq!(loaded.ui.scoped.nav.focus_result, Some(key));
        assert_eq!(loaded.active_viewport().static_key, Some(key));
        loaded
            .show_result_reference(&saved[0], references::ReferenceView::Table, true)
            .unwrap();
        assert!(loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .reference_runs
            .iter()
            .any(|(key, id)| *key == ResultInputKey::Design && *id == saved[0].run));
        assert_eq!(bytes(&loaded.studies.items[s].runs[0].results), original);
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn rejecting_a_main_background_request_while_study_runs_preserves_main_results() {
        let mut app = app();
        app.run_linear_static(LoadCaseId(0));
        assert!(app.core.scoped.results.is_some());
        let before = bytes(&app.core.scoped.results);
        let s = app
            .create_study("二重要求".into(), vec![ElemId(2)])
            .unwrap();
        app.start_study_calculation(s, 0).unwrap();
        app.start_linear_static_job(LoadCaseId(0));
        assert!(app
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("解析実行中"));
        assert!(app.core.scoped.job.is_none());
        assert_eq!(bytes(&app.core.scoped.results), before);
        app.run_linear_static(LoadCaseId(0));
        assert_eq!(bytes(&app.core.scoped.results), before);
        wait(&mut app);
        assert_eq!(bytes(&app.core.scoped.results), before);
    }
}
