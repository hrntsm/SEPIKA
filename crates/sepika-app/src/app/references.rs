use super::*;
use sepika_design_jp::steel_route_two::PositionCheck;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

pub use super::result_validity::ResultInputKey;

pub(super) fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

/// 保存できるプロジェクトの識別。接続・実行許可は含まない。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ProjectReferences {
    pub project: String,
    pub generation: u64,
    pub fixed: Vec<TargetReference>,
    pub fixed_results: Vec<ResultReference>,
    pub saved_input: Option<String>,
    #[serde(default)]
    pub accepted_time_history: Option<String>,
    #[serde(default)]
    pub accepted_lumped_time_history: Option<String>,
}

impl Default for ProjectReferences {
    fn default() -> Self {
        Self {
            project: uuid::Uuid::new_v4().to_string(),
            generation: 0,
            fixed: Vec::new(),
            fixed_results: Vec::new(),
            saved_input: None,
            accepted_time_history: None,
            accepted_lumped_time_history: None,
        }
    }
}

impl ProjectReferences {
    pub(crate) fn advance(&mut self) {
        self.generation = self.generation.checked_add(1).expect("編集世代の上限");
    }
}

/// 名前を用いず、プロジェクトと入力版を完全一致で照合する。
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct InputReference {
    pub project: String,
    pub generation: u64,
    pub input: String,
}

/// 読込セッションにだけ有効な照会先。保存参照・実行許可とは別に照合する。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConnectionReference {
    pub session: String,
    pub input: InputReference,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReferenceTarget {
    Node(NodeId),
    Member(ElemId),
    Section(SectionId),
    Material(MaterialId),
    Story(sepika_core::ids::StoryId),
    Axis { group: usize, axis: usize },
    LoadCase(LoadCaseId),
    Combination(usize),
    Vibration(VibrationCaseId),
    LumpedVibration(LumpedVibrationCaseId),
}

/// 対象存続は入力版内だけで有効。編集・削除・再配置を越えて推定しない。
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TargetReference {
    pub source: InputReference,
    pub target: ReferenceTarget,
    pub identity: String,
    pub lifetime: String,
}

/// 節点・壁の同一実行内の根拠。表示名や表示順には依存しない。
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum DesignCheckKey {
    Joint(NodeId, sepika_design_jp::joint_wiring::JointKind),
    Wall {
        plate: Option<sepika_core::ids::WallPlateId>,
        elem: Option<ElemId>,
        node: Option<NodeId>,
        case: String,
        kind: sepika_design_jp::wall_check::WallCheckKind,
        method: Option<sepika_core::model::RcWallShearMethod>,
    },
}

impl DesignCheckKey {
    pub(super) fn wall(wall: &sepika_design_jp::wall_check::WallCheck) -> Self {
        Self::Wall {
            plate: wall.plate,
            elem: wall.elem,
            node: wall.node,
            case: wall.case.clone(),
            kind: wall.kind,
            method: wall.shear_method,
        }
    }

    pub(super) fn target(&self, model: &sepika_core::model::Model) -> Option<ReferenceTarget> {
        match self {
            Self::Joint(node, _) => Some(ReferenceTarget::Node(*node)),
            Self::Wall {
                elem, node, plate, ..
            } => elem
                .filter(|id| model.element(*id).is_some())
                .map(ReferenceTarget::Member)
                .or_else(|| {
                    node.filter(|id| model.node(*id).is_some())
                        .map(ReferenceTarget::Node)
                })
                .or_else(|| {
                    plate
                        .and_then(|id| model.wall_plates.iter().find(|p| p.id == id))
                        .and_then(|plate| plate.boundary_nodes(model))
                        .and_then(|nodes| nodes.first().copied())
                        .map(ReferenceTarget::Node)
                }),
        }
    }
}

/// 記録された検定成分の評価。未評価がある場合は確認できた超過だけを残す。
pub enum CheckEvidence<'a> {
    Complete {
        check: &'a sepika_design_jp::CheckResult,
        ratio: f64,
        ok: bool,
    },
    Incomplete {
        reason: std::borrow::Cow<'a, str>,
        reviewed: Option<&'a sepika_design_jp::CheckResult>,
        known_ng: Option<f64>,
        exceeded: Vec<&'a sepika_design_jp::CheckComponent>,
    },
    Skipped(&'a str),
}

impl<'a> From<&'a sepika_design_jp::CheckOutcome> for CheckEvidence<'a> {
    fn from(outcome: &'a sepika_design_jp::CheckOutcome) -> Self {
        Self::assessed(outcome, None)
    }
}

impl<'a> CheckEvidence<'a> {
    fn assessed(
        outcome: &'a sepika_design_jp::CheckOutcome,
        review_reason: Option<&'a str>,
    ) -> Self {
        use sepika_design_jp::{ratio_verdict, CheckOutcome};
        match outcome {
            CheckOutcome::Skipped { reason } => Self::Skipped(reason),
            CheckOutcome::Checked(check) => {
                let evaluation = sepika_design_jp::evaluate_check(check);
                if let Some(ratio) = evaluation
                    .valid_max
                    .filter(|_| evaluation.complete && review_reason.is_none())
                {
                    Self::Complete {
                        check,
                        ratio,
                        ok: evaluation.known_ng.is_none(),
                    }
                } else {
                    Self::Incomplete {
                        reason: crate::check_view::unchecked_reason(
                            review_reason,
                            evaluation.complete,
                        ),
                        reviewed: evaluation.complete.then_some(check),
                        known_ng: evaluation.known_ng,
                        exceeded: if evaluation.complete {
                            Vec::new()
                        } else {
                            check
                                .components
                                .iter()
                                .filter(|c| ratio_verdict(c.ratio) == Some(false))
                                .collect()
                        },
                    }
                }
            }
        }
    }
}

/// 部材全体に必要な別途照査を各位置の判定根拠に含める。
pub fn position_evidence(
    positions: &[PositionCheck],
) -> impl Iterator<Item = (&PositionCheck, CheckEvidence<'_>)> {
    let reason = PositionCheck::member_review_reason(positions);
    positions
        .iter()
        .map(move |p| (p, CheckEvidence::assessed(&p.outcome, reason)))
}

#[derive(Default)]
pub struct MemberEvidence<'a> {
    pub checks: Vec<(Option<&'a str>, CheckEvidence<'a>)>,
}

impl MemberEvidence<'_> {
    /// 同じ位置の検定が 1 件以上あり、全項目を評価できた場合に限る。
    pub fn complete(&self) -> bool {
        !self.checks.is_empty()
            && self
                .checks
                .iter()
                .all(|(_, c)| matches!(c, CheckEvidence::Complete { .. }))
    }
}

pub struct DesignCheckEvidence<'a> {
    pub label: String,
    pub source: Option<ResultInputKey>,
    pub outcome: CheckEvidence<'a>,
    pub recommendation: bool,
    pub scope: Option<&'a str>,
}

impl ResultsBundle {
    fn evidence_frame(&self, index: Option<usize>) -> Option<&FrameChecks> {
        match index {
            Some(i) => self.design_rows.get(i).and_then(DesignCheck::checks),
            None if !self.check_all_combinations => Some(self),
            None => None,
        }
    }

    /// 指定した組合せと部材の同一材軸位置に記録された全項目を元の順で返す。
    pub fn member_evidence(
        &self,
        elem: ElemId,
        position: f64,
        index: Option<usize>,
    ) -> MemberEvidence<'_> {
        use sepika_design_jp::steel_route_two::SeismicScope;
        let checks = self
            .evidence_frame(index)
            .into_iter()
            .flat_map(|frame| &frame.member_checks)
            .filter(|m| m.elem == elem)
            .flat_map(|m| position_evidence(&m.positions))
            .filter(|(p, _)| p.xi == position)
            .map(|(p, evidence)| {
                let scope = match p.seismic_scope {
                    Some(SeismicScope::Unavailable) => None,
                    _ => p.scope_description(),
                };
                (scope, evidence)
            })
            .collect();
        MemberEvidence { checks }
    }

    /// 参照した節点または壁の検定を取得する。欠落・重複・対象不一致は拒否する。
    pub fn design_check_evidence(
        &self,
        reference: &ResultReference,
        model: &sepika_core::model::Model,
    ) -> Result<DesignCheckEvidence<'_>, String> {
        let key = reference.display.check.as_ref().ok_or("検定項目が欠落")?;
        if reference.kind != ResultInputKey::Design
            || key.target(model) != Some(reference.target.target)
        {
            return Err("検定対象が一致しません".into());
        }
        fn unique<T>(mut matches: impl Iterator<Item = T>) -> Result<T, String> {
            let result = matches.next().ok_or("参照した検定項目が欠落しています")?;
            if matches.next().is_some() {
                return Err("参照した検定項目が重複しています".into());
            }
            Ok(result)
        }
        let index = reference
            .display
            .combination_id
            .map(|id| self.check_index(id))
            .transpose()?;
        let frame = self
            .evidence_frame(index)
            .ok_or("検定組合せが欠落しています")?;
        let source = self
            .design_rows
            .get(index.unwrap_or(0))
            .map(|row| row.source.into());
        match key {
            DesignCheckKey::Joint(node, kind) => {
                let joint = unique(
                    frame
                        .joint_checks
                        .iter()
                        .filter(|joint| joint.node == *node && &joint.kind == kind),
                )?;
                Ok(DesignCheckEvidence {
                    source,
                    label: format!("節点{}/{}", joint.node.0, joint.label),
                    outcome: (&joint.outcome).into(),
                    recommendation: joint.is_hoop_recommendation(),
                    scope: joint.seismic_scope.as_ref().map(|s| s.description()),
                })
            }
            DesignCheckKey::Wall { .. } => {
                let wall = unique(
                    frame
                        .wall_checks
                        .iter()
                        .filter(|wall| wall.seismic_target && &DesignCheckKey::wall(wall) == key),
                )?;
                Ok(DesignCheckEvidence {
                    source,
                    label: wall.label(),
                    outcome: (&wall.outcome).into(),
                    recommendation: false,
                    scope: wall.seismic_scope.as_ref().map(|s| s.description()),
                })
            }
        }
    }
}

/// 表示条件は計算入力と独立して保存できる。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DisplayConditions {
    #[serde(default)]
    pub combination_id: Option<sepika_core::ids::LoadCombinationId>,
    pub diagram: Option<ReferenceDiagram>,
    pub force_components: Option<[bool; 6]>,
    pub frame: Option<ReferenceTarget>,
    pub direction: Option<String>,
    pub component: Option<String>,
    pub check: Option<DesignCheckKey>,
    pub unit: Option<String>,
    pub position: Option<f64>,
    pub mode: Option<u32>,
    pub step: Option<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReferenceDiagram {
    Shape,
    Deformed,
    Force,
    Mode,
    Hinge,
    TimeHistory,
    LumpedMode,
    LumpedTimeHistory,
}

/// 実行ID・開始入力・計算契約が一致する結果だけを解決する。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResultReference {
    pub source: InputReference,
    pub target: TargetReference,
    pub kind: ResultInputKey,
    pub run: String,
    pub calculation_input: String,
    pub contract: u32,
    pub display: DisplayConditions,
}

#[derive(Clone, Debug)]
pub struct RecordedCalculationInput {
    pub model: sepika_core::model::Model,
    pub settings: RecordedSettings,
}

#[derive(Clone, Debug)]
pub enum RecordedSettings {
    Analysis {
        kind: ResultInputKey,
        cfg: Box<AnalysisSettings>,
        period_s: Option<f64>,
    },
    Design {
        short_term: bool,
        rc_damage_control: bool,
        qd_method: sepika_design_jp::QdMethod,
        rc_shear_amplification: [sepika_design_jp::RcShearAmplification; 2],
        rc_beam_checks: sepika_design_jp::RcBeamChecks,
        rc_column_checks: sepika_design_jp::RcColumnChecks,
        rc_attached_shear: bool,
        steel_compression_method: sepika_design_jp::SteelCompressionMethod,
        steel_route_two: bool,
        column_beam: sepika_design_jp::steel::column_beam::ColumnBeamSettings,
        wall_safety: sepika_design_jp::wall_check::WallSafetySettings,
        source: Option<(ResultInputKey, Option<Box<RecordedCalculationInput>>)>,
    },
    Vibration {
        analysis_identity: String,
        identity: String,
        cfg: Option<Box<AnalysisSettings>>,
    },
}

pub(super) struct RecordedResultReferenceSource {
    combination_id: Option<sepika_core::ids::LoadCombinationId>,
    source: InputReference,
    model: sepika_core::model::Model,
    kind: ResultInputKey,
    run: String,
    calculation_input: String,
    contract: u32,
}

impl RecordedResultReferenceSource {
    pub(super) fn reference(
        &self,
        target: ReferenceTarget,
        display: DisplayConditions,
    ) -> Result<ResultReference, String> {
        let exists = match target {
            ReferenceTarget::Node(id) => self.model.node(id).is_some(),
            ReferenceTarget::Member(id) => self.model.element(id).is_some(),
            ReferenceTarget::Section(id) => self.model.section(id).is_some(),
            ReferenceTarget::Material(id) => self.model.materials.iter().any(|m| m.id == id),
            _ => return Err("この対象の計算時参照は未対応です。".into()),
        };
        if !exists {
            return Err("計算時入力内の対象は取得不能です。".into());
        }
        let identity = String::new();
        let lifetime = digest(
            &bincode::serialize(&(&self.source, target, &identity)).expect("対象参照の直列化"),
        );
        Ok(ResultReference {
            target: TargetReference {
                source: self.source.clone(),
                target,
                identity,
                lifetime,
            },
            source: self.source.clone(),
            kind: self.kind.clone(),
            run: self.run.clone(),
            calculation_input: self.calculation_input.clone(),
            contract: self.contract,
            display: DisplayConditions {
                combination_id: self.combination_id,
                ..display
            },
        })
    }
}

impl App {
    pub fn static_evidence_key(&self, key: StaticKey) -> Option<ResultInputKey> {
        match key {
            StaticKey::Case(key) => Some(ResultInputKey::Static(key)),
            StaticKey::Combo(index) => self
                .core
                .scoped
                .results
                .as_ref()?
                .combos
                .get(index)
                .map(|(_, c)| ResultInputKey::Combo(c.id)),
        }
    }

    pub fn member_check_positions(&self, elem: Option<ElemId>) -> Vec<(ElemId, f64)> {
        let mut seen = std::collections::HashSet::new();
        self.core
            .scoped
            .results
            .iter()
            .flat_map(|bundle| &bundle.member_checks)
            .filter(|member| elem.is_none_or(|id| member.elem == id))
            .flat_map(|member| member.positions.iter().map(|p| (member.elem, p.xi)))
            .filter(|&(id, xi)| seen.insert((id, xi.to_bits())))
            .collect()
    }

    /// 計算時の節点座標と指定された全体座標方向の静的変位 \[mm\]。対象や成分が不明な場合はエラー。
    pub fn static_displacement_evidence(
        &self,
        reference: &ResultReference,
        model: &sepika_core::model::Model,
    ) -> Result<([f64; 3], f64), String> {
        let ReferenceTarget::Node(id) = reference.target.target else {
            return Err("計算時節点は取得不能です。".into());
        };
        let component = match reference.display.direction.as_deref() {
            Some("X") => 0,
            Some("Y") => 1,
            Some("Z") => 2,
            _ => return Err("変位の全体座標方向は未対応・取得不能です。".into()),
        };
        if reference.display.component.as_deref() != Some("節点変位")
            || reference.display.unit.as_deref() != Some("mm")
        {
            return Err("変位の成分・単位は未対応です。".into());
        }
        let index = model
            .nodes
            .iter()
            .position(|node| node.id == id)
            .ok_or("計算時節点は取得不能です。")?;
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        let key = match &reference.kind {
            ResultInputKey::Static(key) => StaticKey::Case(*key),
            ResultInputKey::Combo(id) => StaticKey::Combo(
                bundle
                    .combos
                    .iter()
                    .position(|(_, c)| &c.id == id)
                    .ok_or("参照した静的結果は取得不能です。")?,
            ),
            _ => return Err("この参照の静的変位表示は未対応です。".into()),
        };
        let result = self
            .static_result(key)
            .ok_or("参照した静的結果は取得不能です。")?;
        let value = result
            .disp
            .get(index)
            .map(|values| values[component])
            .filter(|value| value.is_finite())
            .ok_or("指定節点の変位は欠落・取得不能です。")?;

        Ok((model.nodes[index].coord, value))
    }

    /// 保存された計算時入力内の対象から参照を作る。現行入力への対応は推定しない。
    pub fn recorded_target_result_reference(
        &self,
        kind: ResultInputKey,
        target: ReferenceTarget,
        display: DisplayConditions,
    ) -> Result<ResultReference, String> {
        self.recorded_result_reference_source(kind)?
            .reference(target, display)
    }

    pub(super) fn recorded_result_reference_source(
        &self,
        kind: ResultInputKey,
    ) -> Result<RecordedResultReferenceSource, String> {
        let (source, model) = self.calculation_snapshot(&kind)?;
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        let bytes = &bundle
            .input_records
            .iter()
            .find(|(key, _)| *key == kind)
            .ok_or("計算時入力は取得不能です。")?
            .1;
        let run = bundle
            .reference_runs
            .iter()
            .find(|(key, _)| *key == kind)
            .ok_or("実行識別は取得不能です。")?
            .1
            .clone();
        let contract = if kind == ResultInputKey::Design {
            bundle.design_contract_version
        } else {
            bundle.analysis_contract_version
        }
        .ok_or("計算契約は取得不能です。")?;
        Ok(RecordedResultReferenceSource {
            combination_id: if kind == ResultInputKey::Design {
                bundle.detail_id()
            } else {
                None
            },
            source,
            model,
            calculation_input: bundle.reference_digest(&kind, bytes)?,
            kind,
            run,
            contract,
        })
    }

    /// ユーザーが確定した解析設定を適用し、変更がある場合だけ編集世代を進める。
    pub fn commit_analysis_settings(&mut self, next: AnalysisSettings) -> bool {
        if bincode::serialize(&self.core.analysis_cfg).expect("解析設定の直列化")
            == bincode::serialize(&next).expect("解析設定の直列化")
        {
            return false;
        }
        let lumped_identity = self.lumped_model_input_identity();
        self.core.analysis_cfg = next;
        self.invalidate_frame_preparation_if_auto_load_inputs_changed();
        if lumped_identity != self.lumped_model_input_identity() {
            self.invalidate_lumped_mass_view();
        }
        self.core.scoped.references.advance();
        self.core.scoped.staleness.mark_non_calc_edited();
        true
    }

    pub(in crate::app) fn accept_time_history_reference(
        &mut self,
        source: &TimeHistorySource,
        lumped: bool,
    ) {
        let state = &mut self.core.scoped.references;
        let accepted = if lumped {
            &mut state.accepted_lumped_time_history
        } else {
            &mut state.accepted_time_history
        };
        if accepted.as_ref() != Some(&source.raw_identity) {
            *accepted = Some(source.raw_identity.clone());
            state.advance();
            self.core.scoped.staleness.mark_non_calc_edited();
        }
    }

    pub fn connection_reference(&self) -> ConnectionReference {
        ConnectionReference {
            session: self.core.scoped.reference_session.clone(),
            input: self.input_reference(),
        }
    }

    pub fn validate_connection_reference(
        &self,
        reference: &ConnectionReference,
    ) -> Result<(), String> {
        if reference.session != self.core.scoped.reference_session {
            return Err("接続セッションが異なります。保存参照から実行許可を再開しません。".into());
        }
        if reference.input != self.input_reference() {
            return Err("接続先の入力版が異なります。".into());
        }
        Ok(())
    }

    pub(crate) fn result_source_reference(&self) -> InputReference {
        self.core
            .scoped
            .applying_result_source
            .clone()
            .unwrap_or_else(|| self.input_reference())
    }

    fn reference_input_identity(&self, cfg: AnalysisSettings) -> String {
        let mut input = self.core.model.clone();
        let member_ids: Vec<_> = input
            .elements
            .iter()
            .filter(|element| element.kind != sepika_core::model::ElementKind::PanelZone)
            .map(|element| element.id)
            .collect();
        input.mass_method = cfg.mass_method;
        // 削除を拒否したモデルも、準備計算で診断する前に元のパネルと参照を含めて識別する必要がある。
        let _ = sepika_element::springs::panel_gen::clear_generated_panels(&mut input);
        input.load_cases.retain(|case| {
            case.origin != sepika_core::model::LoadCaseOrigin::Generated
                || case.nodal.iter().any(|load| !load.source.is_auto())
                || case.member.iter().any(|load| !load.source.is_auto())
        });
        for case in &mut input.load_cases {
            case.kind = case.explicit_input_kind();
            case.origin = sepika_core::model::LoadCaseOrigin::Explicit;
        }
        let model = &input;
        let definitions: Vec<_> = model
            .load_cases
            .iter()
            .map(|case| (case.id, &case.name, case.kind))
            .collect();
        let names: Vec<_> = model
            .sections
            .iter()
            .map(|s| &s.name)
            .chain(model.materials.iter().map(|m| &m.name))
            .chain(model.stories.iter().map(|s| &s.name))
            .chain(model.floor_regions.iter().flat_map(|r| {
                std::iter::once(&r.name).chain(r.secondary_beams.iter().map(|member| &member.name))
            }))
            .chain(model.wall_regions.iter().flat_map(|r| {
                std::iter::once(&r.name).chain(r.posts.iter().map(|member| &member.name))
            }))
            .chain(
                model
                    .unassigned_beams
                    .iter()
                    .chain(&model.unassigned_posts)
                    .map(|member| &member.name),
            )
            .collect();
        digest(
            &bincode::serialize(&(
                sepika_job::weight_preparation::weight_input_key(model, model.mass_method),
                &model.axes,
                &model.combinations,
                member_ids,
                cfg,
                &self.core.scoped.references.accepted_time_history,
                &self.core.scoped.references.accepted_lumped_time_history,
                definitions,
                names,
            ))
            .expect("入力参照の直列化"),
        )
    }

    pub(crate) fn account_preparation_revision(&mut self, before: &InputReference, revision: u64) {
        if self.reference_input_identity(self.core.analysis_cfg) == before.input {
            let added = self
                .core
                .scoped
                .undo
                .revision()
                .checked_sub(revision)
                .expect("準備計算のUndo revision");
            self.core.scoped.reference_preparation_revisions = self
                .core
                .scoped
                .reference_preparation_revisions
                .checked_add(added)
                .expect("準備計算revisionの上限");
        }
    }

    /// 指定対象がすべて現在の入力に存在するときだけ固定参照を置き換える。
    pub fn freeze_references(&mut self, selected: Vec<ReferenceTarget>) -> Result<(), String> {
        let input = self.input_reference();
        self.core.scoped.references.fixed = selected
            .into_iter()
            .map(|target| self.target_reference_at(target, input.clone()))
            .collect::<Result<_, _>>()?;
        self.core.scoped.staleness.mark_non_calc_edited();
        Ok(())
    }

    pub fn pin_result_reference(&mut self, reference: ResultReference) {
        self.core.scoped.references.fixed_results.push(reference);
        self.core.scoped.staleness.mark_non_calc_edited();
    }

    pub fn saved_references(&self) -> ProjectReferences {
        let mut saved = self.core.scoped.references.clone();
        let input = self.input_reference();
        saved.generation = input.generation;
        saved.saved_input = Some(input.input);
        saved
    }

    pub(crate) fn restore_references(&mut self, saved: Option<ProjectReferences>) {
        if let Some(saved) = saved {
            self.core.scoped.references = saved;
            let actual = self.input_reference().input;
            if self.core.scoped.references.saved_input.as_ref() != Some(&actual) {
                self.core.scoped.references.advance();
            }
        }
    }

    pub(super) fn input_generation(&self) -> u64 {
        self.core
            .scoped
            .references
            .generation
            .checked_add(self.core.scoped.undo.revision())
            .and_then(|generation| {
                generation.checked_sub(self.core.scoped.reference_preparation_revisions)
            })
            .expect("編集世代の上限")
    }

    pub fn input_reference(&self) -> InputReference {
        self.input_reference_with_settings(self.core.analysis_cfg)
    }

    pub(super) fn input_reference_with_settings(&self, cfg: AnalysisSettings) -> InputReference {
        let state = &self.core.scoped.references;
        InputReference {
            project: state.project.clone(),
            generation: self.input_generation(),
            input: self.reference_input_identity(cfg),
        }
    }

    pub fn target_reference(&self, target: ReferenceTarget) -> Result<TargetReference, String> {
        self.target_reference_at(target, self.input_reference())
    }

    pub fn target_reference_at(
        &self,
        target: ReferenceTarget,
        source: InputReference,
    ) -> Result<TargetReference, String> {
        if !self.reference_target_exists(target) {
            return Err("対象が存在しません。".into());
        }
        let identity = match target {
            ReferenceTarget::LoadCase(id) => digest(
                &bincode::serialize(
                    &self
                        .core
                        .model
                        .load_cases
                        .iter()
                        .find(|case| case.id == id)
                        .map(|case| (case.id, &case.name, case.explicit_input_kind())),
                )
                .expect("荷重ケースの直列化"),
            ),
            ReferenceTarget::Vibration(id) => digest(
                &bincode::serialize(
                    &self
                        .core
                        .model
                        .vibration_cases
                        .iter()
                        .find(|case| case.id == id),
                )
                .expect("振動ケースの直列化"),
            ),
            ReferenceTarget::LumpedVibration(id) => digest(
                &bincode::serialize(
                    &self
                        .core
                        .model
                        .lumped_vibration_cases
                        .iter()
                        .find(|case| case.id == id),
                )
                .expect("質点系振動ケースの直列化"),
            ),
            _ => String::new(),
        };
        let lifetime =
            digest(&bincode::serialize(&(&source, target, &identity)).expect("対象参照の直列化"));
        Ok(TargetReference {
            source,
            target,
            identity,
            lifetime,
        })
    }

    pub fn reference_target_exists(&self, target: ReferenceTarget) -> bool {
        match target {
            ReferenceTarget::Node(id) => self.core.model.nodes.iter().any(|n| n.id == id),
            ReferenceTarget::Member(id) => self.core.model.element(id).is_some(),
            ReferenceTarget::Section(id) => self.core.model.sections.iter().any(|s| s.id == id),
            ReferenceTarget::Material(id) => self.core.model.materials.iter().any(|m| m.id == id),
            ReferenceTarget::Story(id) => self.core.model.stories.iter().any(|s| s.id == id),
            ReferenceTarget::Axis { group, axis } => self
                .core
                .model
                .axes
                .get(group)
                .and_then(|g| g.axes.get(axis))
                .is_some(),
            ReferenceTarget::LoadCase(id) => {
                self.core.model.load_cases.iter().any(|case| case.id == id)
            }
            ReferenceTarget::Combination(index) => {
                self.core.model.combinations.get(index).is_some()
            }
            ReferenceTarget::Vibration(id) => self
                .core
                .model
                .vibration_cases
                .iter()
                .any(|case| case.id == id),
            ReferenceTarget::LumpedVibration(id) => self
                .core
                .model
                .lumped_vibration_cases
                .iter()
                .any(|case| case.id == id),
        }
    }

    pub fn resolve_target_reference(
        &self,
        reference: &TargetReference,
    ) -> Result<ReferenceTarget, String> {
        self.resolve_target_reference_at(reference, &self.input_reference())
    }

    pub fn resolve_target_reference_at(
        &self,
        reference: &TargetReference,
        current: &InputReference,
    ) -> Result<ReferenceTarget, String> {
        if current.project != reference.source.project {
            return Err("別プロジェクトの参照です。".into());
        }
        if *current != reference.source {
            return Err("入力版が異なります。固定対象を現在の入力へ読み替えません。".into());
        }
        let expected = self.target_reference_at(reference.target, current.clone())?;
        if expected.lifetime != reference.lifetime {
            return Err("対象の存続識別が一致しません。".into());
        }
        Ok(reference.target)
    }

    pub fn result_reference(
        &self,
        target: TargetReference,
        kind: ResultInputKey,
        display: DisplayConditions,
    ) -> Result<ResultReference, String> {
        self.resolve_target_reference(&target)?;
        self.require_result_input(kind.clone())?;
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        let input = bundle
            .input_records
            .iter()
            .find(|(key, _)| *key == kind)
            .ok_or("計算時入力は取得不能です。")?;
        let run = bundle
            .reference_runs
            .iter()
            .find(|(key, _)| *key == kind)
            .ok_or("実行識別がありません。結果を再実行してください。")?;
        let contract = if kind == ResultInputKey::Design {
            bundle.design_contract_version
        } else {
            bundle.analysis_contract_version
        }
        .ok_or("計算契約が不明です。")?;
        let source = bundle
            .reference_sources
            .iter()
            .find(|(key, _)| *key == kind)
            .ok_or("計算時の入力識別がありません。")?
            .1
            .clone();
        if target.source != source {
            return Err(
                "対象参照は計算時の入力版と異なります。計算時入力を閲覧してください。".into(),
            );
        }
        Ok(ResultReference {
            source,
            target,
            display: DisplayConditions {
                combination_id: if kind == ResultInputKey::Design {
                    bundle.detail_id()
                } else {
                    None
                },
                ..display
            },
            calculation_input: bundle.reference_digest(&kind, &input.1)?,
            kind,
            run: run.1.clone(),
            contract,
        })
    }

    /// 保持された計算用モデルを返す。完全な編集モデルの欠落を現在入力から補完しない。
    pub fn result_input_snapshot(
        &self,
        reference: &ResultReference,
    ) -> Result<sepika_core::model::Model, String> {
        self.recorded_result_input(reference)
            .map(|input| input.model)
    }

    pub fn resolve_result_reference(
        &self,
        reference: &ResultReference,
    ) -> Result<ReferenceTarget, String> {
        self.result_input_snapshot(reference)?;
        self.require_result_input(reference.kind.clone())?;
        self.resolve_target_reference(&reference.target)
    }

    pub fn calculation_snapshot(
        &self,
        kind: &ResultInputKey,
    ) -> Result<(InputReference, sepika_core::model::Model), String> {
        self.recorded_calculation_input(kind)
            .map(|(source, input)| (source, input.model))
    }

    pub fn recorded_calculation_input(
        &self,
        kind: &ResultInputKey,
    ) -> Result<(InputReference, RecordedCalculationInput), String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        let source = bundle
            .reference_sources
            .iter()
            .find(|(key, _)| key == kind)
            .ok_or("計算時の入力版は取得不能です。")?
            .1
            .clone();
        if source.project != self.core.scoped.references.project {
            return Err("別プロジェクトの結果です。".into());
        }
        let (_, bytes) = bundle
            .input_records
            .iter()
            .find(|(key, _)| key == kind)
            .ok_or("計算時入力は取得不能です。")?;
        let cfg = bundle
            .reference_vibration_settings
            .iter()
            .find(|(key, _)| key == kind)
            .map(|(_, cfg)| *cfg);
        Ok((
            source,
            super::result_validity::decode_bundle_input(
                kind,
                bytes,
                cfg,
                Some(bundle),
                bundle.detail_index,
            )?,
        ))
    }

    pub fn recorded_result_input(
        &self,
        reference: &ResultReference,
    ) -> Result<RecordedCalculationInput, String> {
        if reference.target.source != reference.source {
            return Err("結果と対象の入力版が一致しません。".into());
        }
        let lifetime = digest(
            &bincode::serialize(&(
                &reference.target.source,
                reference.target.target,
                &reference.target.identity,
            ))
            .expect("対象参照の直列化"),
        );
        if lifetime != reference.target.lifetime {
            return Err("対象の存続識別が一致しません。".into());
        }
        let state = &self.core.scoped.references;
        if state.project != reference.source.project {
            return Err("別プロジェクトの結果です。".into());
        }
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        if !bundle
            .reference_runs
            .iter()
            .any(|(key, run)| *key == reference.kind && *run == reference.run)
        {
            return Err("参照した実行結果は取得不能です。".into());
        }
        if !bundle
            .reference_sources
            .iter()
            .any(|(key, source)| *key == reference.kind && *source == reference.source)
        {
            return Err("計算時の入力版が一致しません。".into());
        }
        let contract = if reference.kind == ResultInputKey::Design {
            bundle.design_contract_version
        } else {
            bundle.analysis_contract_version
        };
        if contract != Some(reference.contract) {
            return Err("計算契約が一致しません。".into());
        }
        let (_, bytes) = bundle
            .input_records
            .iter()
            .find(|(key, _)| *key == reference.kind)
            .ok_or("計算時入力は取得不能です。")?;
        if bundle.reference_digest(&reference.kind, bytes)? != reference.calculation_input {
            return Err("計算時入力の識別が一致しません。".into());
        }
        let cfg = bundle
            .reference_vibration_settings
            .iter()
            .find(|(key, _)| *key == reference.kind)
            .map(|(_, cfg)| *cfg);
        super::result_validity::decode_bundle_input(
            &reference.kind,
            bytes,
            cfg,
            Some(bundle),
            reference
                .display
                .combination_id
                .map(|id| bundle.check_index(id))
                .transpose()?,
        )
    }
}

impl super::ResultsBundle {
    pub(super) fn reference_digest(
        &self,
        key: &ResultInputKey,
        bytes: &[u8],
    ) -> Result<String, String> {
        if let ResultInputKey::Combo(id) = key {
            let (name, combo) = self.recorded_combination(*id)?;
            Ok(digest(
                &bincode::serialize(&(digest(bytes), id, name, &combo.terms))
                    .map_err(|e| e.to_string())?,
            ))
        } else {
            Ok(digest(bytes))
        }
    }
}
