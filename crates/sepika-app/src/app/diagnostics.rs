//! 保持している計算結果の診断と直近の試行を、画面の選択に依存せず工程順に返す。
use super::*;
pub(super) mod archive;
pub mod output;
use sepika_job::holding::points::holding_run_sign;
use sepika_solver::nonlinear::pushover::{PushoverResult, PushoverSign};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Stage {
    Input,
    Preparation,
    Static,
    Combination,
    Modal,
    Pushover,
    TimeHistory,
    Lumped,
    LumpedTimeHistory,
    Design,
    Ultimate,
    Holding,
}
impl Stage {
    pub fn label(self) -> &'static str {
        match self {
            Self::Input => "モデル整合性",
            Self::Preparation => "準備計算",
            Self::Static => "静的解析",
            Self::Combination => "組合せ解析",
            Self::Modal => "固有値解析",
            Self::Pushover => "増分解析",
            Self::TimeHistory => "立体時刻歴解析",
            Self::Lumped => "質点系",
            Self::LumpedTimeHistory => "質点系時刻歴解析",
            Self::Design => "断面検定",
            Self::Ultimate => "終局検定",
            Self::Holding => "保有水平耐力",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiagnosticScope {
    Input,
    Preparation,
    Static(StaticCaseKey),
    StaticBatch,
    Combo(sepika_core::ids::LoadCombinationId),
    Modal,
    Pushover(SeismicDir, PushoverSign),
    History {
        lumped: bool,
        nonlinear: bool,
        identity: String,
        wave: String,
    },
    Lumped,
    Floor,
    Wave(bool),
    Ultimate(SeismicDir, PushoverSign, bool),
    Holding(SeismicDir, PushoverSign),
    Design,
}
impl DiagnosticScope {
    pub(super) fn history(source: &TimeHistorySource, lumped: bool) -> Self {
        Self::History {
            lumped,
            nonlinear: if lumped {
                source.cfg.lumped_nonlinear
            } else {
                source.cfg.th_nonlinear
            },
            identity: source.identity.clone(),
            wave: source.wave_name.clone(),
        }
    }
    fn stage(&self) -> Stage {
        match self {
            Self::Input => Stage::Input,
            Self::Preparation => Stage::Preparation,
            Self::Static(_) | Self::StaticBatch => Stage::Static,
            Self::Combo(_) => Stage::Combination,
            Self::Modal => Stage::Modal,
            Self::Pushover(..) => Stage::Pushover,
            Self::History { lumped: true, .. } | Self::Wave(true) => Stage::LumpedTimeHistory,
            Self::History { lumped: false, .. } | Self::Wave(false) => Stage::TimeHistory,
            Self::Lumped => Stage::Lumped,
            Self::Design | Self::Floor => Stage::Design,
            Self::Ultimate(..) => Stage::Ultimate,
            Self::Holding(..) => Stage::Holding,
        }
    }
    fn label(&self) -> String {
        match self {
            Self::Static(StaticCaseKey::User(id)) => format!("ケース ID {}", id.0),
            Self::Static(StaticCaseKey::Seismic(dir)) => format!("地震 {dir:?}"),
            Self::StaticBatch => "一括".into(),
            Self::Floor => "床板・小梁・間柱".into(),
            Self::Combo(id) => format!("組合せ ID {}", id.0),
            Self::Wave(_) => "入力波".into(),
            Self::Ultimate(dir, sign, push) => format!(
                "{} {dir:?} {}",
                if *push {
                    "確定総応答"
                } else {
                    "長期組合せ・付着照査方向"
                },
                sign.label()
            ),
            Self::Pushover(dir, sign) | Self::Holding(dir, sign) => {
                format!("{dir:?} {}", sign.label())
            }
            Self::History {
                nonlinear, wave, ..
            } => format!("{} {wave}", if *nonlinear { "非線形" } else { "線形" }),
            _ => String::new(),
        }
    }
    fn failure_code(&self) -> &'static str {
        match self {
            Self::Static(_) => "D09004",
            Self::Combo(_) => "D09005",
            Self::StaticBatch => "D09006",
            Self::Modal => "D09007",
            Self::Pushover(..) => "D09008",
            Self::History { lumped: false, .. } => "D09009",
            Self::Lumped => "D09010",
            Self::History { lumped: true, .. } => "D09011",
            Self::Design => "D09012",
            Self::Wave(false) => "D09016",
            Self::Wave(true) => "D09017",
            Self::Ultimate(..) => "D08011",
            Self::Holding(..) => "D08012",
            Self::Floor => "D09014",
            Self::Preparation | Self::Input => "D08002",
        }
    }
}

/// 剛域比が入力確認の目安を超えるときに真。
pub fn rigid_zone_warning(ratio: f64) -> bool {
    ratio > 0.5
}

#[derive(Clone, PartialEq, Serialize, Deserialize)]
pub(super) struct Review {
    section: DiagnosticSection,
    settings: Vec<u8>,
    generation: u64,
    source: Option<archive::ReviewSource>,
}

pub(super) struct Attempt {
    settings: Vec<u8>,
    scope: DiagnosticScope,
    generation: u64,
    diagnostic: Diagnostic,
    input: Option<Vec<u8>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Status {
    NotRun,
    Current,
    Failed,
    Previous,
    Stale,
    Excluded,
}
impl Status {
    pub fn label(self) -> &'static str {
        match self {
            Self::NotRun => "未実行",
            Self::Current => "実行済み",
            Self::Failed => "今回失敗",
            Self::Previous => "前回結果",
            Self::Stale => "現在の入力条件と不一致",
            Self::Excluded => "対象外",
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct DiagnosticGroup {
    pub diagnostic: Diagnostic,
    pub occurrences: usize,
    pub first_step: Option<u32>,
    pub last_step: Option<u32>,
    pub peak_ratio: Option<f64>,
    /// 実際に記録したステップ。回数しか記録されていない場合は空。
    pub steps: Vec<u32>,
}
impl From<Diagnostic> for DiagnosticGroup {
    fn from(d: Diagnostic) -> Self {
        Self {
            steps: d.step.into_iter().collect(),
            first_step: d.step,
            last_step: d.step,
            diagnostic: d,
            occurrences: 1,
            peak_ratio: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct DiagnosticSection {
    pub stage: Stage,
    pub scope: Option<DiagnosticScope>,
    pub label: String,
    pub status: Status,
    pub rows: Vec<DiagnosticGroup>,
}

impl DiagnosticSection {
    pub(in crate::app) fn new(scope: DiagnosticScope, status: Status) -> Self {
        Self {
            stage: scope.stage(),
            label: scope.label(),
            scope: Some(scope),
            status,
            rows: vec![],
        }
    }
    fn from_validation(scope: DiagnosticScope, valid: Result<(), String>) -> Self {
        let mut section = Self::new(scope, Status::Current);
        if let Err(reason) = valid {
            section.status = Status::Stale;
            section.add(Diagnostic::new("D09015", DiagSeverity::Info, reason));
        }
        section
    }

    pub(in crate::app) fn add(&mut self, d: Diagnostic) {
        self.rows.push(d.into());
    }
    fn history(&mut self, count: usize, lumped: bool, detail: Option<String>) {
        if count > 0 {
            let code = if lumped { "D06057" } else { "D06056" };
            let mut row = DiagnosticGroup::from(Diagnostic::warning(
                code,
                detail.map_or_else(
                    || "反復が収束しなかった時刻ステップがあります".to_owned(),
                    |message| format!("反復が収束しなかった時刻ステップがあります。{message}"),
                ),
            ));
            row.occurrences = count;
            self.rows.push(row);
        }
    }
    fn pushover(&mut self, po: &PushoverResult, model: &sepika_core::model::Model) {
        use std::collections::HashMap;
        let mut indexes = HashMap::new();
        let mut add = |mut d: Diagnostic, step: u32, ratio: Option<f64>| {
            d.step = Some(step);
            let member = match d.target {
                Some(DiagTarget::Member(id)) => id,
                _ => unreachable!(),
            };
            let index = *indexes
                .entry((d.code.clone(), member, d.position.clone()))
                .or_insert(self.rows.len());
            let ratio = ratio.filter(|r| r.is_finite());
            if let Some(group) = self.rows.get_mut(index) {
                group.occurrences += 1;
                group.steps.push(step);
                group.first_step = group.first_step.min(Some(step));
                group.last_step = group.last_step.max(Some(step));
                if ratio > group.peak_ratio {
                    group.peak_ratio = ratio;
                    group.diagnostic = d;
                }
            } else {
                self.rows.push(DiagnosticGroup {
                    peak_ratio: ratio,
                    ..d.into()
                });
            }
        };
        for record in &po.steel_limit_checks {
            if let Some(d) = sepika_design_jp::steel::limits::steel_diagnostic(&record.check) {
                add(d, record.step, record.check.ratio);
            }
        }
        for shear in &po.shear_diagnostics {
            let code = if shear.is_rc { "D06049" } else { "D06050" };
            add(
                Diagnostic::warning(code, &shear.reason)
                    .member(shear.elem)
                    .at(shear.location()),
                shear.step,
                None,
            );
        }
        let expanded = sepika_core::wall_expand::with_wall_elements(model);
        for (diagnostic, steps) in po.beam_reference_diagnostics(&expanded) {
            self.rows.push(DiagnosticGroup {
                occurrences: steps.len().max(1),
                first_step: steps.first().copied(),
                last_step: steps.last().copied(),
                steps,
                ..diagnostic.into()
            });
        }
        for d in po.analysis_diagnostics(&expanded) {
            self.add(d);
        }
        if let Some(reason) = &po.steel_design_issue {
            self.add(Diagnostic::warning("D07015", reason));
        }
        if let Some(d) = po.termination.diagnostic() {
            self.add(d);
        }
    }
}

#[derive(PartialEq, Eq)]
pub struct DiagnosticStamp {
    generation: u64,
    revision: u64,
    settings: Vec<u8>,
    held: usize,
}
impl App {
    pub(super) fn review_settings(&self, scope: &DiagnosticScope) -> Vec<u8> {
        let mut cfg = self.core.analysis_cfg;
        match *scope {
            DiagnosticScope::Holding(dir, sign) => {
                cfg.push_sign = sign;
                if let Some(entry) = self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|b| {
                        b.calculation_records
                            .holding
                            .iter()
                            .find(|h| h.direction == dir && h.sign == sign)
                    })
                    .and_then(|h| h.details.evaluation.as_ref())
                    .filter(|e| {
                        e.ds.run_id != e.capacity.run_id
                            && cfg.push_drift_denom == e.capacity.conditions.push_drift_denom
                            && e.ds.conditions.push_sign == sign
                            && e.capacity.conditions.push_sign == sign
                            && e.ds.conditions.push_dir == dir
                            && e.capacity.conditions.push_dir == dir
                            && cfg.push_use_drift_angle
                            && e.ds.conditions.push_use_drift_angle
                            && e.capacity.conditions.push_use_drift_angle
                            && self.same_holding_loading(
                                dir,
                                &self.result_input_with_settings(
                                    &ResultInputKey::Pushover(dir),
                                    e.ds.conditions,
                                ),
                                e.ds.conditions,
                                e.capacity.conditions,
                            )
                    })
                {
                    cfg.push_drift_denom = entry.ds.conditions.push_drift_denom;
                }
                let bond = self
                    .has_bond_records(dir, sign)
                    .then(|| self.bond_settings());
                let enabled = self
                    .bond_members()
                    .next()
                    .map(|_| self.core.ultimate_include_bond);
                rmp_serde::to_vec(&(
                    Self::relevant_settings(&ResultInputKey::Pushover(dir), cfg),
                    bond,
                    enabled,
                    self.core.design_frame,
                    self.core.design_rank_auto,
                    (!self.core.design_rank_auto).then_some(self.core.design_rank),
                    self.core.wall_structure,
                ))
            }
            DiagnosticScope::Ultimate(dir, sign, _) => {
                cfg.push_sign = sign;
                let source = if self.core.ultimate_use_pushover || self.has_beam_inputs(dir, sign) {
                    ResultInputKey::Pushover(dir)
                } else {
                    ResultInputKey::Design
                };
                rmp_serde::to_vec(&(
                    Self::relevant_settings(&source, cfg),
                    self.bond_settings(),
                    self.core.ultimate_include_bond,
                ))
            }
            _ => unreachable!("検定の入力条件"),
        }
        .expect("検定条件")
    }
    pub(super) fn invalidate_pushover_reviews(&mut self, dir: SeismicDir, sign: PushoverSign) {
        let bond_signs = [PushoverSign::Positive, PushoverSign::Negative]
            .into_iter()
            .filter(|&sign| self.has_beam_inputs(dir, sign))
            .collect::<Vec<_>>();
        self.core
            .scoped
            .review_diagnostics
            .retain(|r| match r.section.scope {
                Some(DiagnosticScope::Holding(d, s)) => (d, s) != (dir, sign),
                Some(DiagnosticScope::Ultimate(d, sign, pushover)) => {
                    d != dir || !(pushover || bond_signs.contains(&sign))
                }
                _ => true,
            });
        self.core.scoped.diagnostic_revision += 1;
    }
    pub(super) fn holding_input_changed(
        &mut self,
        dir: SeismicDir,
        sign: PushoverSign,
        affects_ultimate: bool,
    ) {
        let uses_bond = self.has_beam_inputs(dir, sign);
        let scoped = &mut self.core.scoped;
        if let Some(bundle) = &mut scoped.results {
            for input in &mut bundle.holding_evaluations {
                if input.point.direction == dir && input.conditions.push_sign == sign {
                    input.member_reviews.clear();
                }
            }
            bundle.calculation_records.forget_holding(dir, sign);
        }
        scoped.review_diagnostics.retain(|r| match r.section.scope {
            Some(DiagnosticScope::Holding(d, s)) => (d, s) != (dir, sign),
            Some(DiagnosticScope::Ultimate(d, s, pushover)) => {
                (d, s) != (dir, sign) || !affects_ultimate || !(pushover || uses_bond)
            }
            _ => true,
        });
        scoped.diagnostic_revision += 1;
        scoped.staleness.unsaved_changes = true;
        if scoped
            .holding_capacity_source
            .as_ref()
            .is_some_and(|s| (s.direction, s.ds_conditions.push_sign) == (dir, sign))
        {
            scoped.holding_capacity_source = None;
        }
    }
    pub(super) fn record_review(&mut self, section: DiagnosticSection) {
        self.record_review_from(section, false);
    }

    pub(super) fn record_review_from(&mut self, mut section: DiagnosticSection, adopted_qu: bool) {
        let scope = section.scope.as_ref().expect("検定範囲");
        let source = self.review_source(scope, adopted_qu);
        if let Some(archive::ReviewSource::Confirmed { step, .. }) = source {
            if section.status == Status::Current {
                section.label.push_str(&format!("（第{step}ステップ）"));
            }
        }
        self.store_review(Review {
            generation: self.input_generation(),
            settings: self.review_settings(scope),
            section,
            source,
        });
    }

    fn store_review(&mut self, review: Review) {
        let scoped = &mut self.core.scoped;
        if let Some(saved) = scoped
            .review_diagnostics
            .iter_mut()
            .find(|r| r.section.scope == review.section.scope)
        {
            if *saved == review {
                return;
            }
            *saved = review;
        } else {
            scoped.review_diagnostics.push(review);
        }
        scoped.diagnostic_revision += 1;
    }
    pub fn diagnostic_stamp(&self) -> DiagnosticStamp {
        DiagnosticStamp {
            generation: self.input_generation(),
            revision: self.core.scoped.diagnostic_revision,
            settings: rmp_serde::to_vec(&(
                self.core.analysis_cfg,
                self.core
                    .scoped
                    .review_diagnostics
                    .iter()
                    .map(|r| self.review_settings(r.section.scope.as_ref().expect("検定範囲")))
                    .collect::<Vec<_>>(),
            ))
            .expect("解析設定の直列化"),
            held: self
                .core
                .scoped
                .results
                .as_ref()
                .map_or(0, |b| b.holding_evaluations.len()),
        }
    }
    fn diagnostic_input(&self, scope: &DiagnosticScope) -> Option<Vec<u8>> {
        let key = match scope {
            DiagnosticScope::Pushover(dir, sign) => {
                let mut cfg = self.core.analysis_cfg;
                cfg.push_sign = *sign;
                return Some(self.result_input_with_settings(&ResultInputKey::Pushover(*dir), cfg));
            }
            DiagnosticScope::Lumped => {
                return Some(self.lumped_model_input_identity().into_bytes())
            }
            DiagnosticScope::Wave(_)
            | DiagnosticScope::Preparation
            | DiagnosticScope::StaticBatch
            | DiagnosticScope::Floor
            | DiagnosticScope::Design => return rmp_serde::to_vec(&self.core.analysis_cfg).ok(),
            DiagnosticScope::Modal => ResultInputKey::Modal,
            DiagnosticScope::Static(id) => ResultInputKey::Static(*id),
            DiagnosticScope::Combo(id) => ResultInputKey::Combo(*id),
            _ => return None,
        };
        Some(self.result_input(&key))
    }
    pub(super) fn clear_attempt(&mut self, scope: &DiagnosticScope) {
        use DiagnosticScope as Scope;
        let changes_gravity = match scope {
            Scope::Static(StaticCaseKey::User(changed)) => self
                .ultimate_gravity_sources()
                .is_ok_and(|mut sources| sources.any(|(id, _, _)| id == *changed)),
            _ => false,
        };
        self.core
            .scoped
            .review_diagnostics
            .retain(|review| match (&review.section.scope, scope) {
                (Some(Scope::Holding(d, _)), Scope::Static(StaticCaseKey::Seismic(changed))) => {
                    d != changed
                }
                (Some(Scope::Ultimate(_, _, false)), Scope::Static(StaticCaseKey::User(_))) => {
                    !changes_gravity
                }
                (Some(Scope::Holding(..) | Scope::Ultimate(_, _, false)), Scope::StaticBatch) => {
                    false
                }
                (Some(Scope::Holding(..) | Scope::Ultimate(_, _, true)), Scope::Modal) => {
                    !matches!(self.core.analysis_cfg.ai_mode, AiMode::SemiPrecise)
                }
                _ => true,
            });
        self.core.scoped.diagnostic_revision += 1;
        self.core
            .scoped
            .diagnostic_attempts
            .retain(|a| &a.scope != scope);
    }
    pub(super) fn record_attempt(&mut self, scope: DiagnosticScope, d: Diagnostic) {
        self.clear_attempt(&scope);
        let input = self.diagnostic_input(&scope);
        let generation = self.input_generation();
        self.core
            .scoped
            .diagnostic_attempts
            .retain(|a| a.generation == generation);
        self.core.scoped.diagnostic_attempts.push(Attempt {
            settings: rmp_serde::to_vec(&self.core.analysis_cfg).expect("解析設定の直列化"),
            scope,
            generation,
            diagnostic: d,
            input,
        });
    }
    pub(super) fn calculation_error(&mut self, scope: DiagnosticScope, error: impl Into<String>) {
        let error = error.into();
        let diagnostic = Diagnostic::new(scope.failure_code(), DiagSeverity::Error, &error);
        self.record_attempt(scope, diagnostic);
        self.report_error(error);
    }

    pub(super) fn preparation_section(&self) -> DiagnosticSection {
        let state = &self.core.scoped;
        let mut prep = DiagnosticSection::new(DiagnosticScope::Preparation, Status::NotRun);
        if let Some(p) = &state.preparation {
            if state.staleness.preparation_stale
                || self.core.model.mass_method != self.core.analysis_cfg.mass_method
            {
                prep.status = Status::Stale;
            } else {
                prep.status = Status::Current;
                prep.rows = p.notices.iter().cloned().map(Into::into).collect();
                if let Some(note) = &p.seismic_note {
                    prep.add(Diagnostic::new("D08003", DiagSeverity::Info, note));
                }
                if p.seismic.as_ref().is_some_and(|sm| sm.clamped_negative_pi) {
                    prep.add(Diagnostic::warning("D04005","層の水平外力 Pi の負値を 0 に制限しました。階の地震用重量 Wi の並びを確認してください。"));
                }
                for zone in &p.rigid_zones {
                    if rigid_zone_warning(zone.ratio) {
                        prep.add(
                            Diagnostic::warning(
                                "D09003",
                                format!(
                                    "剛域比 {:.3}。材長と剛域長を確認してください。",
                                    zone.ratio
                                ),
                            )
                            .member(zone.elem)
                            .at(zone.direction.to_string()),
                        );
                    }
                }
                for skip in &p.torsion_skipped {
                    prep.add(
                        Diagnostic::warning(
                            "D08004",
                            format!(
                                "節点 {} の回転拘束を確認できないため、ねじり解放を見送りました。",
                                skip.node.0
                            ),
                        )
                        .member(skip.elem),
                    );
                }
            }
        }
        if let Some(Err((_, reason))) = self.current_frame_preparation() {
            prep.status = Status::Failed;
            prep.add(Diagnostic::new("D08002", DiagSeverity::Error, reason));
        }
        prep
    }

    fn pushover_runs(b: &ResultsBundle) -> impl Iterator<Item = (SeismicDir, &PushoverResult)> {
        let mut seen = std::collections::HashSet::new();
        [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .enumerate()
            .flat_map(|(ix, dir)| {
                b.pushover_for_dir(dir)
                    .into_iter()
                    .chain(b.rc_beam_opposite_runs[ix].as_deref())
                    .map(move |run| (dir, run))
            })
            .chain(
                b.holding_evaluations
                    .iter()
                    .map(|h| (h.point.direction, &h.run)),
            )
            .filter(move |(_, run)| run.wall_run.as_ref().is_none_or(|r| seen.insert(&r.run_id)))
    }

    fn pushover_row(&self, dir: SeismicDir, run: &PushoverResult) -> DiagnosticSection {
        let scope = DiagnosticScope::Pushover(dir, holding_run_sign(run));
        let mut row = DiagnosticSection::new(scope, Status::Current);
        row.pushover(run, &self.core.model);
        if let Err(reason) = run.target_qu_evaluation(&self.core.model, dir) {
            row.add(Diagnostic::warning("D06051", reason));
        }
        row
    }

    fn pushover_sections(
        &self,
        b: &ResultsBundle,
        sections: &mut Vec<DiagnosticSection>,
        recorded: bool,
    ) {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        for (dir, run) in Self::pushover_runs(b) {
            let sign = holding_run_sign(run);
            let scope = DiagnosticScope::Pushover(dir, sign);
            let identity = run.wall_run.as_ref();
            let id = identity.map(|r| &r.run_id);
            let mut cfg = self.core.analysis_cfg;
            cfg.push_sign = sign;
            let mut valid = b.analysis_contract_version
                == Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION)
                && identity.is_some_and(|r| r.input_generation.is_some());
            let mut points = Vec::new();
            for held in b.holding_evaluations.iter().filter(|h| {
                h.point.direction == dir
                    && h.conditions.push_sign == sign
                    && Some(&h.point.run_id) == id
                    && h.run
                        .wall_run
                        .as_ref()
                        .is_some_and(|r| r.run_id == h.point.run_id)
            }) {
                cfg = held.conditions;
                valid &= identity.and_then(|r| r.input_generation.as_ref())
                    == Some(&held.point.input_generation)
                    && holding_run_sign(&held.run) == sign
                    && held.conditions.push_dir == dir;
                let purpose = match held.point.purpose {
                    EvaluationPurpose::Ds => "Ds判定用",
                    EvaluationPurpose::HoldingCapacity => "保有耐力比較用",
                };
                points.push(format!("{purpose}（第{}ステップ）", held.point.step));
            }
            let settings = Self::relevant_settings(&ResultInputKey::Pushover(dir), cfg);
            if !recorded {
                valid &= identity.and_then(|r| r.input_generation.as_ref())
                    == Some(&self.result_input_with_settings(&ResultInputKey::Pushover(dir), cfg));
            }
            let mut row = if !valid {
                DiagnosticSection::new(scope, Status::Stale)
            } else if recorded {
                b.calculation_records
                    .pushover
                    .iter()
                    .find(|r| {
                        r.section.scope.as_ref() == Some(&scope)
                            && r.run_id.as_ref() == id
                            && r.input == self.input_reference_with_settings(settings)
                    })
                    .map(|r| r.section.clone())
                    .unwrap_or_else(|| DiagnosticSection::new(scope, Status::Stale))
            } else {
                self.pushover_row(dir, run)
            };
            if !points.is_empty() {
                row.label.push('　');
                row.label.push_str(&points.join("・"));
            }
            sections.push(row);
        }
    }
    fn dynamic_sections(
        &self,
        b: &ResultsBundle,
        sections: &mut Vec<DiagnosticSection>,
        recorded: bool,
    ) {
        use DiagnosticScope as Scope;
        for case in &self.core.model.vibration_cases {
            let Some((_, response)) = b.time_histories.iter().find(|(id, _)| *id == case.id) else {
                continue;
            };
            let mut row = DiagnosticSection::from_validation(
                Scope::History {
                    lumped: false,
                    nonlinear: case.nonlinear,
                    identity: case.input_identity.clone().unwrap_or_default(),
                    wave: case.wave_name.clone(),
                },
                self.require_result_input(ResultInputKey::TimeHistory(case.id)),
            );
            row.label.push_str(&format!(" ID {}", case.id.0));
            if row.status == Status::Current {
                row.history(response.non_converged_steps, false, None);
                let damping = if recorded {
                    b.calculation_records
                        .damping
                        .iter()
                        .find(|(id, _)| *id == case.id)
                        .map(|(_, d)| d.clone())
                } else {
                    b.reference_vibration_settings
                        .iter()
                        .find(|(key, _)| *key == ResultInputKey::TimeHistory(case.id))
                        .and_then(|(_, cfg)| cfg.damping_diagnostic())
                };
                if let Some(d) = damping {
                    row.add(d);
                }
            }
            sections.push(row);
        }
        if let Some(identity) = &b.lumped_input_identity {
            sections.push(DiagnosticSection::new(
                Scope::Lumped,
                if *identity == self.lumped_model_input_identity() {
                    Status::Current
                } else {
                    Status::Stale
                },
            ));
        }
        for case in &self.core.model.lumped_vibration_cases {
            let Some((_, result)) = b.lumped_results.iter().find(|(id, _)| *id == case.id) else {
                continue;
            };
            let mut row = DiagnosticSection::from_validation(
                Scope::History {
                    lumped: true,
                    nonlinear: case.nonlinear,
                    identity: case.input_identity.clone().unwrap_or_default(),
                    wave: case.wave_name.clone(),
                },
                self.require_result_input(ResultInputKey::LumpedTimeHistory(case.id)),
            );
            row.label.push_str(&format!(" ID {}", case.id.0));
            if let Some(response) = result
                .response
                .as_ref()
                .filter(|_| row.status == Status::Current)
            {
                row.history(
                    response.non_converged_steps,
                    true,
                    response.damping_gap_message(),
                );
            }
            sections.push(row);
        }
    }
    pub(super) fn design_sections(&self, b: &ResultsBundle, sections: &mut Vec<DiagnosticSection>) {
        use DiagnosticScope as Scope;
        if !b.design_rows.is_empty()
            || b.input_records
                .iter()
                .any(|(k, _)| *k == ResultInputKey::Design)
        {
            if let Err(reason) = self.require_design_input() {
                sections.push(DiagnosticSection::from_validation(
                    Scope::Design,
                    Err(reason),
                ));
            } else {
                let has_floor = !b.beam_checks.is_empty() || !b.slab_checks.is_empty();
                if has_floor {
                    let mut row = DiagnosticSection::new(Scope::Floor, Status::Current);
                    row.rows = sepika_design_jp::floor::secondary_diagnostics(&b.beam_checks)
                        .into_iter()
                        .chain(sepika_design_jp::floor::slab_diagnostics(&b.slab_checks))
                        .map(Into::into)
                        .collect();
                    sections.push(row);
                }
                if (b.design_rows.is_empty() && !has_floor) || !b.unassigned.joint_checks.is_empty()
                {
                    let mut row = DiagnosticSection::new(Scope::Design, Status::Current);
                    row.rows = b
                        .unassigned
                        .calculation_diagnostics()
                        .into_iter()
                        .map(Into::into)
                        .collect();
                    sections.push(row);
                }
                for (index, check) in b.design_rows.iter().enumerate() {
                    let mut row = DiagnosticSection::new(Scope::Design, Status::Current);
                    row.label = match ResultInputKey::from(check.source) {
                        ResultInputKey::Static(key) => Scope::Static(key).label(),
                        _ => b.check_name(Some(index)).into(),
                    };
                    match &check.status {
                        CheckStatus::Checked(frame) => {
                            row.rows = frame
                                .calculation_diagnostics()
                                .into_iter()
                                .map(Into::into)
                                .collect()
                        }
                        CheckStatus::Failed(reason) => {
                            row.status = Status::Failed;
                            row.add(Diagnostic::new("D07025", DiagSeverity::Error, reason));
                        }
                        CheckStatus::DisplayOnly => {
                            row.status = Status::Excluded;
                            row.add(Diagnostic::new(
                                "D09013",
                                DiagSeverity::Info,
                                "表示専用の組合せは断面検定対象外です",
                            ));
                        }
                    }
                    sections.push(row);
                }
            }
        }
    }
    fn apply_attempts(&self, sections: &mut Vec<DiagnosticSection>, recorded: bool) {
        use DiagnosticScope as Scope;
        let state = &self.core.scoped;
        for attempt in &state.diagnostic_attempts {
            if attempt.generation != self.input_generation()
                || if recorded && matches!(attempt.scope, Scope::Pushover(..) | Scope::Lumped) {
                    Some(&attempt.settings)
                        != rmp_serde::to_vec(&self.core.analysis_cfg).ok().as_ref()
                } else {
                    attempt.input != self.diagnostic_input(&attempt.scope)
                }
            {
                continue;
            }
            if attempt.scope == Scope::Floor {
                if let Some(row) = sections
                    .iter_mut()
                    .find(|s| s.scope == Some(Scope::Floor) && s.status == Status::Current)
                {
                    row.status = Status::Failed;
                    row.add(attempt.diagnostic.clone());
                    continue;
                }
            }
            if attempt.scope == Scope::Preparation {
                let prep = sections
                    .iter_mut()
                    .find(|s| s.stage == Stage::Preparation)
                    .expect("準備計算の診断欄");
                prep.status = Status::Failed;
                prep.add(attempt.diagnostic.clone());
                continue;
            }
            let failed = attempt.diagnostic.severity == DiagSeverity::Error;
            let mut row = DiagnosticSection::new(
                attempt.scope.clone(),
                if failed {
                    Status::Failed
                } else {
                    Status::Excluded
                },
            );
            row.add(attempt.diagnostic.clone());
            if failed {
                for previous in sections.iter_mut() {
                    if previous.scope == row.scope && previous.status == Status::Current {
                        previous.status = Status::Previous;
                    }
                }
            }
            sections.push(row);
        }
    }
    fn include_unexecuted(&self, sections: &mut Vec<DiagnosticSection>) {
        use DiagnosticScope as Scope;
        for scope in self
            .core
            .model
            .load_cases
            .iter()
            .map(|c| Scope::Static(self.static_case_key(c.id)))
            .chain(
                self.core
                    .model
                    .combinations
                    .iter()
                    .map(|c| Scope::Combo(c.id)),
            )
        {
            if !sections.iter().any(|s| s.scope.as_ref() == Some(&scope)) {
                sections.push(DiagnosticSection::new(scope, Status::NotRun));
            }
        }
        for dir in [SeismicDir::X, SeismicDir::Y] {
            if !sections
                .iter()
                .any(|s| matches!(s.scope,Some(Scope::Pushover(d,_)) if d==dir))
            {
                sections.push(DiagnosticSection {
                    stage: Stage::Pushover,
                    scope: None,
                    label: format!("{dir:?}"),
                    status: Status::NotRun,
                    rows: vec![],
                });
            }
        }
        for stage in [
            Stage::Static,
            Stage::Combination,
            Stage::Modal,
            Stage::TimeHistory,
            Stage::Lumped,
            Stage::LumpedTimeHistory,
            Stage::Design,
            Stage::Ultimate,
            Stage::Holding,
        ] {
            if !sections.iter().any(|s| s.stage == stage) {
                sections.push(DiagnosticSection {
                    stage,
                    scope: None,
                    label: String::new(),
                    status: Status::NotRun,
                    rows: vec![],
                });
            }
        }
    }
    /// 入力確認、準備計算、解析、検定の順。失敗時に保持した前回結果は独立して返す。
    pub fn diagnostic_report(&self) -> Vec<DiagnosticSection> {
        self.collect_diagnostics(false)
    }

    pub(super) fn recorded_diagnostics(&self) -> Vec<DiagnosticSection> {
        self.collect_diagnostics(true)
    }

    pub(super) fn record_pushover_diagnostics(&mut self) {
        let b = self.core.scoped.results.as_ref().unwrap();
        let dir = self.core.analysis_cfg.push_dir;
        let run = b.pushover_for_dir(dir).unwrap();
        let settings =
            Self::relevant_settings(&ResultInputKey::Pushover(dir), self.core.analysis_cfg);
        let record = calculation_records::PushoverRecord {
            input: self.input_reference_with_settings(settings),
            settings,
            section: self.pushover_row(dir, run),
            run_id: run.wall_run.as_ref().map(|r| r.run_id.clone()),
        };
        let kept: Vec<_> = Self::pushover_runs(b)
            .filter_map(|(_, run)| run.wall_run.as_ref().map(|r| r.run_id.clone()))
            .collect();
        let records = &mut self
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .calculation_records
            .pushover;
        records.retain(|r| {
            r.run_id.as_ref().is_some_and(|id| kept.contains(id))
                && (r.run_id != record.run_id || r.section.scope != record.section.scope)
        });
        records.push(record);
    }

    fn collect_diagnostics(&self, recorded: bool) -> Vec<DiagnosticSection> {
        use DiagnosticScope as Scope;
        let state = &self.core.scoped;
        let mut sections = Vec::new();
        let mut input = DiagnosticSection::new(Scope::Input, Status::Current);
        let issues = if recorded && state.staleness.diagnostics_stale {
            input.status = Status::Stale;
            Vec::new()
        } else if state.staleness.diagnostics_stale {
            self.input_diagnostics()
        } else {
            state.diagnostics.clone()
        };
        input.rows = issues.into_iter().map(Into::into).collect();
        sections.push(input);
        sections.push(if !recorded {
            self.preparation_section()
        } else if let Some(Err((_, reason))) = self.current_frame_preparation() {
            let mut failed = DiagnosticSection::new(Scope::Preparation, Status::Failed);
            failed.add(Diagnostic::new("D08002", DiagSeverity::Error, reason));
            failed
        } else if state.preparation.is_none() {
            DiagnosticSection::new(Scope::Preparation, Status::NotRun)
        } else if state.staleness.preparation_stale
            || self.core.model.mass_method != self.core.analysis_cfg.mass_method
        {
            DiagnosticSection::new(Scope::Preparation, Status::Stale)
        } else {
            state
                .preparation_diagnostics
                .clone()
                .unwrap_or_else(|| DiagnosticSection::new(Scope::Preparation, Status::Stale))
        });
        if let Some(b) = &state.results {
            for (key, _) in b.statics.iter() {
                sections.push(DiagnosticSection::from_validation(
                    Scope::Static(*key),
                    self.require_result_input(ResultInputKey::Static(*key)),
                ));
            }
            for (name, combo) in &b.combos {
                let mut row = DiagnosticSection::from_validation(
                    Scope::Combo(combo.id),
                    if recorded {
                        self.require_input_record(ResultInputKey::Combo(combo.id))
                    } else {
                        self.require_result_input(ResultInputKey::Combo(combo.id))
                    },
                );
                row.label.push_str(&format!(" {name}"));
                sections.push(row);
            }
            if b.modal.is_some() {
                sections.push(DiagnosticSection::from_validation(
                    Scope::Modal,
                    self.require_result_input(ResultInputKey::Modal),
                ));
            }
            self.pushover_sections(b, &mut sections, recorded);
            if recorded {
                if b.has_design_results() {
                    match self.recorded_design(b) {
                        Ok(record) => sections.extend(record.diagnostics.iter().cloned()),
                        Err(reason) => sections.push(DiagnosticSection::from_validation(
                            Scope::Design,
                            Err(reason),
                        )),
                    }
                }
            } else {
                self.design_sections(b, &mut sections);
            }
            self.dynamic_sections(b, &mut sections, recorded);
        }
        for review in &state.review_diagnostics {
            let mut section = review.section.clone();
            if review.generation != self.input_generation()
                || review.settings
                    != self.review_settings(section.scope.as_ref().expect("検定範囲"))
            {
                section.status = Status::Stale;
                section.rows.clear();
            }
            sections.push(section);
        }
        self.apply_attempts(&mut sections, recorded);
        self.include_unexecuted(&mut sections);
        sections.sort_by_key(|row| (row.stage, row.status != Status::Failed));
        sections
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_solver::nonlinear::pushover::PushoverTermination;

    #[test]
    fn 固有値と線形非線形時刻歴を別々に保持し未収束回数は対象ケースだけに示す() {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        app.load_model(model);
        app.generate_stories_action();
        app.run_eigen(1);
        app.core.analysis_cfg.th_duration = 0.1;
        app.core.analysis_cfg.th_damping = 0.02;
        app.core.analysis_cfg.th_damping_model =
            sepika_job::settings::ThDampingModel::StiffnessProportional;
        for nonlinear in [false, true] {
            app.core.analysis_cfg.th_nonlinear = nonlinear;
            app.run_time_history_sample();
            assert!(
                app.core.scoped.last_error.is_none(),
                "{:?}",
                app.core.scoped.last_error
            );
        }
        let histories = &mut app.core.scoped.results.as_mut().unwrap().time_histories;
        assert_eq!(histories.len(), 2);
        histories[1].1.non_converged_steps = 3;
        let sections = app.diagnostic_report();
        assert!(sections
            .iter()
            .any(|s| s.stage == Stage::Modal && s.status == Status::Current));
        let current = sections
            .iter()
            .filter(|s| s.stage == Stage::TimeHistory && s.status == Status::Current)
            .collect::<Vec<_>>();
        assert_eq!(current.len(), 2);
        assert!(matches!(
            current[0].scope,
            Some(DiagnosticScope::History {
                nonlinear: false,
                ..
            })
        ));
        assert!(current[0].rows.is_empty());
        assert!(matches!(
            current[1].scope,
            Some(DiagnosticScope::History {
                nonlinear: true,
                ..
            })
        ));
        assert_eq!(current[1].rows[0].diagnostic.code, "D06056");
        assert_eq!(current[1].rows[0].occurrences, 3);
        assert!(current[1]
            .rows
            .iter()
            .any(|r| r.diagnostic.code == "D06062"));
        app.core.analysis_cfg.th_damping = 0.;
        assert!(app.diagnostic_csv().contains("D06062"));
    }

    #[test]
    fn 入力のエラーを準備や未実行の解析と区別して再チェックする() {
        let mut app = App::default();
        let report = app.diagnostic_report();
        assert!(report[0]
            .rows
            .iter()
            .any(|row| row.diagnostic.code == "D06002"
                && row.diagnostic.severity == DiagSeverity::Error));
        assert_eq!(report[1].status, Status::NotRun);
        app.load_model(crate::sample::portal_frame());
        app.run_preparation();
        let report = app.diagnostic_report();
        assert_eq!(report[1].status, Status::Current);
        assert!(!report[0]
            .rows
            .iter()
            .any(|row| row.diagnostic.code == "D06002"));
        assert!(!rigid_zone_warning(0.5));
        assert!(rigid_zone_warning(0.501));
    }

    #[test]
    fn 失敗の診断は保存時の記録に残り変更後の入力には混ざらない() {
        let mut app = portal();
        app.apply_job_result(JobResult::Pushover(Box::new(Err("再計算エラー".into()))));
        let path = crate::app::tests::test_tmp().join("failed-diagnostics.ovika");
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        assert!(loaded.diagnostic_csv().contains("D09008"));
        assert!(loaded.diagnostic_csv().contains("前回結果"));
        loaded.save_project_to(path.clone());
        loaded.open_project_from(path);
        loaded.core.analysis_cfg.push_steps += 1;
        assert!(!loaded.diagnostic_csv().contains("D09008"));
        assert!(output::diagnostic_csv(&loaded.core.scoped.saved_diagnostics).contains("D09008"));
    }

    #[test]
    fn 検定の実行前と失敗を区別し方向を切り替えても診断を保持する() {
        let mut app = App::default();
        assert!(app
            .diagnostic_report()
            .iter()
            .any(|s| s.stage == Stage::Ultimate && s.status == Status::NotRun));
        let before = app.diagnostic_csv();
        assert!(app.ultimate_review().is_err());
        assert!(app.holding_review().calculation.is_err());
        assert_eq!(app.diagnostic_csv(), before);
        assert!(app.run_ultimate_review().is_err());
        assert!(app.run_holding_review().calculation.is_err());
        let csv = app.diagnostic_csv();
        assert!(csv.contains("D08011") && csv.contains("D08012"));
        app.set_pushover_view_dir(SeismicDir::Y);
        assert_eq!(app.diagnostic_csv(), csv);
        app.set_ultimate_include_bond(!app.core.ultimate_include_bond);
        assert!(!app.diagnostic_csv().contains("D08011"));
        assert!(app.diagnostic_csv().contains("D08012"));
        assert!(app.run_ultimate_review().is_err());
        let before_wave_change = app.diagnostic_csv();
        app.core.analysis_cfg.th_damping = 0.125;
        assert_eq!(before_wave_change, app.diagnostic_csv());
        app.set_wall_structure(!app.core.wall_structure);
        assert!(app.diagnostic_csv().contains("D08011"));
        assert!(!app.diagnostic_csv().contains("D08012"));
    }

    #[test]
    fn 静的応答の終局検定は無関係な荷重と増分解析の評価点を変えても残る() {
        let mut app = App::default();
        app.core.ultimate_use_pushover = false;
        assert!(app.run_ultimate_review().is_err());
        assert!(app.run_holding_review().calculation.is_err());
        let dir = app.core.scoped.pushover_view_dir;
        let sign = app.core.analysis_cfg.push_sign;
        app.clear_attempt(&DiagnosticScope::Static(StaticCaseKey::User(
            sepika_core::ids::LoadCaseId(42),
        )));
        app.holding_input_changed(dir, sign, true);
        app.invalidate_pushover_reviews(dir, sign);
        let csv = app.diagnostic_csv();
        assert!(csv.contains("D08011"));
        assert!(!csv.contains("D08012"));
    }

    #[test]
    fn 診断章は入力を再確認せず現在と保存時を分ける() {
        let mut app = App::default();
        app.calculation_error(DiagnosticScope::Modal, "保存時のエラー");
        app.core.scoped.saved_diagnostics = app.recorded_diagnostics();
        app.clear_attempt(&DiagnosticScope::Modal);
        app.core.scoped.staleness.diagnostics_stale = true;
        let html = app.diagnostic_chapter();
        let (current, saved) = html.split_once("プロジェクト保存時の記録（履歴）").unwrap();
        assert!(current.contains(Status::Stale.label()));
        assert!(!current.contains("保存時のエラー"));
        assert!(saved.contains("保存時のエラー"));
    }

    #[test]
    fn 出力は文字を保護し飛び飛びの発生箇所と最大比を保持する() {
        let mut app = portal();
        let mut run = app.displayed_pushover().unwrap().clone();
        run.steel_limit_checks = vec![
            crate::app::tests::steel_width_record(1, 2, true, 1.2),
            crate::app::tests::steel_width_record(2, 2, true, 1.3),
            crate::app::tests::steel_width_record(7, 2, true, 1.1),
        ];
        app.apply_job_result(JobResult::Pushover(Box::new(Ok(run))));
        app.calculation_error(DiagnosticScope::Modal, "=1+2,\"試験\"\n<script>");
        let csv = app.diagnostic_csv();
        assert!(csv.starts_with("工程,対象範囲,状態,重要度,コード,"));
        assert!(csv.contains("'=1+2,\"\"試験\"\"") && csv.contains("1～2、7"));
        let html = app.diagnostic_chapter();
        assert!(html.contains("&lt;script&gt;") && !html.contains("<script>"));
        assert!(html.contains("発生3回") && html.contains("最大比 1.3000（ステップ 2）"));
        assert!(crate::summary::build_report_csv(&app).ends_with(&csv));
    }

    fn portal() -> App {
        let mut app = App::default();
        let mut model =
            crate::app::tests::with_explicit_pushover_gravity(crate::sample::portal_frame());
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        app.load_model(model);
        app.generate_stories_action();
        app.core.analysis_cfg.push_steps = 2;
        app.run_pushover();
        app
    }
    #[test]
    fn 増分解析の再実行は同じ方向と符号の保有水平耐力の診断だけを取り消す() {
        use PushoverSign::{Negative, Positive};
        use SeismicDir::{X, Y};

        for sign in [Positive, Negative] {
            let mut app = portal();
            for (dir, s) in [(X, Positive), (X, Negative), (Y, Positive), (Y, Negative)] {
                app.set_pushover_view_dir(dir);
                app.core.analysis_cfg.push_sign = s;
                let _ = app.run_holding_review();
            }
            app.core.analysis_cfg.push_dir = X;
            app.core.analysis_cfg.push_sign = sign;
            app.run_pushover();
            assert!(
                app.core.scoped.last_error.is_none(),
                "{:?}",
                app.core.scoped.last_error
            );
            let mut labels = app
                .diagnostic_report()
                .into_iter()
                .filter(|section| section.stage == Stage::Holding && !section.rows.is_empty())
                .map(|section| section.label)
                .collect::<Vec<_>>();
            labels.sort();
            let opposite = match sign {
                Positive => "X 負加力",
                Negative => "X 正加力",
            };
            assert_eq!(labels, [opposite, "Y 正加力", "Y 負加力"]);
        }
    }

    #[test]
    fn 長期曲げ省略の診断は実行記録の条件で切り替わる() {
        let mut app = portal();
        let mut run = app.displayed_pushover().unwrap().clone();
        for omitted in [false, true, false] {
            run.wall_run.as_mut().unwrap().gravity_bending_omitted = omitted;
            app.apply_job_result(JobResult::Pushover(Box::new(Ok(run.clone()))));
            let csv = app.diagnostic_csv();
            assert_eq!(csv.contains("D06059"), omitted);
            assert!(csv.contains("D06060") && csv.contains("D06061"));
        }
    }

    #[test]
    fn 部材と材端ごとに発生回数と最大比の位置を保存結果から復元する() {
        let mut app = portal();
        let mut run = app.displayed_pushover().unwrap().clone();
        run.steel_limit_checks = (1..=100)
            .map(|step| {
                crate::app::tests::steel_width_record(
                    step,
                    2,
                    true,
                    if step == 43 { 1.5 } else { 1.1 },
                )
            })
            .collect();
        run.steel_limit_checks
            .push(crate::app::tests::steel_width_record(40, 2, false, 1.2));
        run.steel_limit_checks
            .push(crate::app::tests::steel_width_record(50, 1, true, 1.3));
        app.apply_job_result(JobResult::Pushover(Box::new(Ok(run))));
        let path = crate::app::tests::test_tmp().join("diagnostics.ovika");
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path);
        for session in [&app, &loaded] {
            let report = session.diagnostic_report();
            assert!(report.windows(2).all(|s| s[0].stage <= s[1].stage));
            let rows = report
                .iter()
                .flat_map(|s| &s.rows)
                .filter(|r| r.diagnostic.code == "D07004")
                .collect::<Vec<_>>();
            assert_eq!(rows.len(), 3, "{:?}", session.core.scoped.last_error);
            let row = rows[0];
            assert_eq!(row.diagnostic.target, Some(DiagTarget::Member(ElemId(2))));
            assert_eq!(row.diagnostic.position.as_deref(), Some("i端"));
            assert_eq!(
                (row.occurrences, row.first_step, row.last_step),
                (100, Some(1), Some(100))
            );
            assert_eq!((row.peak_ratio, row.diagnostic.step), (Some(1.5), Some(43)));
            assert_eq!(rows[1].diagnostic.position.as_deref(), Some("j端"));
            assert_eq!(rows[2].occurrences, 1);
        }
    }
    #[test]
    fn 別方向の表示と実行で直近失敗と前回結果を失わず条件変更で無効にする() {
        let mut app = portal();
        let mut run = app.displayed_pushover().unwrap().clone();
        run.termination = PushoverTermination::TangentSingular { load_factor: 0.5 };
        app.apply_job_result(JobResult::Pushover(Box::new(Ok(run.clone()))));
        app.apply_job_result(JobResult::Pushover(Box::new(Err("再計算失敗".into()))));
        let statuses = |app: &App| {
            app.diagnostic_report()
                .into_iter()
                .filter(|s| matches!(s.scope, Some(DiagnosticScope::Pushover(SeismicDir::X, _))))
                .map(|s| {
                    (
                        s.status,
                        s.rows.iter().any(|r| r.diagnostic.code == "D09008"),
                        s.rows.iter().any(|r| r.diagnostic.code == "D06044"),
                    )
                })
                .collect::<Vec<_>>()
        };
        let expected = [
            (Status::Failed, true, false),
            (Status::Previous, false, true),
        ];
        assert_eq!(statuses(&app), expected);
        assert!(app
            .diagnostic_report()
            .iter()
            .any(|s| s.stage == Stage::Modal && s.status == Status::NotRun));
        app.set_pushover_view_dir(SeismicDir::Y);
        app.core.analysis_cfg.push_dir = SeismicDir::Y;
        app.run_pushover();
        assert_eq!(statuses(&app), expected);
        app.core.analysis_cfg.push_steps = 3;
        assert_eq!(statuses(&app), [(Status::Stale, false, false)]);
        app.core.analysis_cfg.push_steps = 2;
        app.core.analysis_cfg.push_dir = SeismicDir::X;
        app.apply_job_result(JobResult::Pushover(Box::new(Ok(run))));
        assert_eq!(statuses(&app), [(Status::Current, false, true)]);
    }
}
