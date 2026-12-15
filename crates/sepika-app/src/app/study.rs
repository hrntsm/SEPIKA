pub mod adoption;
pub mod comparison;
use super::*;
use serde::{Deserialize, Serialize};
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StudySettings {
    #[serde(default)]
    rc_bond_records: result_validity::RcBondRecords,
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
    pub fn capture(core: &AppCore) -> Self {
        Self {
            rc_bond_records: core.scoped.rc_bond_records.clone(),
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
        core.scoped
            .rc_bond_records
            .clone_from(&self.rc_bond_records);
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
    pub fn capture(core: &AppCore) -> Self {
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
    pub fn core(&self) -> AppCore {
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
}
impl Slot {
    fn new(input: &StudyInput) -> Self {
        Self { core: input.core() }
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
    pub proposals: Vec<Proposal>,
    pub runs: Vec<StudyRun>,
    pub decisions: Vec<adoption::Decision>,
}
#[derive(Clone, Serialize, Deserialize)]
pub struct ReferencedResult {
    #[serde(default)]
    pub expected_checks: Option<comparison::ExpectedChecks>,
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
#[serde(deny_unknown_fields)]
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
    pub expected_result_checks: Option<comparison::ExpectedChecks>,
    pub preparation: Option<PreparationResult>,
    #[serde(skip)]
    frame_analysis: Option<FramePreparationState>,
    pub last_static: Option<StaticKey>,
    pub app_version: String,
    pub created: SystemTime,
    pub notice: Option<String>,
    pub error: Option<String>,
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
    pub fn original_scope_error(&self) -> Option<String> {
        self.results.as_ref().and_then(|bundle| {
            comparison::validate_expected_bundle(self.expected_result_checks.as_ref(), bundle).err()
        })
    }
    pub fn referenced_result(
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
    pub name: String,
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
}
#[derive(Serialize, Deserialize)]
pub struct SavedStudies {
    items: Vec<SavedStudy>,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct SavedStudy {
    purpose: String,
    notes: String,
    fixed: Vec<references::TargetReference>,
    baseline: StudyInput,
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
            if resume {
                worker.resume_pending_analysis();
            } else {
                worker.request_analysis(PendingAnalysis::StaticAll);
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
            proposals: vec![Proposal {
                name: "基準案".into(),
                state: Some(state),
            }],
            runs: Vec::new(),
            decisions: Vec::new(),
        });
        self.mark_study_dirty();
        index
    }
    fn mark_study_dirty(&mut self) {
        self.studies.dirty = true;
        self.core.scoped.staleness.mark_non_calc_edited();
    }
    fn take_active_slot(&mut self) -> Slot {
        Slot {
            core: std::mem::take(&mut self.core),
        }
    }
    pub fn put_slot(&mut self, slot: Slot) {
        self.core = slot.core;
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
    pub fn switch_study_with_view(&mut self, next: Location) -> Result<Option<Slot>, String> {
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
    /// 削除した案の識別子を返す。
    pub fn delete_comparison(&mut self, s: usize, p: usize) -> Result<String, String> {
        if p == 0 {
            return Err("基準案は削除できません".into());
        }
        if self.studies.running.as_ref().is_some_and(|r| r.study == s) {
            return Err("この検討は計算中です".into());
        }
        let input = self.proposal_input(s, p);
        if self.studies.items[s]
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
        Ok(input.references.proposal)
    }
    pub fn retain_study_view_references(&mut self) {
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
    pub fn activate_study_result_reference(
        &mut self,
        reference: &references::ResultReference,
    ) -> bool {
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
            return reference.kind == ResultInputKey::Design;
        }
        let Some(Location::History(s, r)) = self.study_result_location(reference) else {
            return false;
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
            return true;
        }
        false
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
            input,
            worker: Box::default(),
            preparing,
        });
        self.mark_study_dirty();
        Ok(())
    }
    /// 未設定の割当領域を確認する必要がある検討のモデルを返す。
    pub fn pending_study_confirmation(&self) -> Option<&sepika_core::model::Model> {
        let running = self.studies.running.as_ref()?;
        let core = &running.worker.core;
        core.scoped
            .pending_unset_analysis
            .as_ref()
            .map(|_| &core.model)
    }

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
    pub fn study_result_view(&self, reference: &references::ResultReference) -> Option<App> {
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
        assert!(app.pending_study_confirmation().is_some());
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
