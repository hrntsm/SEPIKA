use super::super::*;

use std::collections::HashMap;

use crate::app::result_validity::decode_recorded_input;
use sepika_core::model::ElementKind;
use sepika_element::frame::beam::MemberForces;
use sepika_job::member_design::{
    check_members, same_saved_member_forces, MemberDesignInput, SavedSteelBeamInput,
};
use sepika_solver::statics::linear::StaticOnce;

fn unique_static_result<'a>(
    mut responses: impl Iterator<Item = &'a StaticOnce>,
) -> Result<&'a StaticOnce, &'static str> {
    let response = responses
        .next()
        .ok_or("選択した荷重状態の保存解析結果がありません")?;
    if responses.next().is_some() {
        return Err("選択した荷重状態の保存解析結果が重複しています");
    }
    Ok(response)
}

fn index_member_rows(
    forces: &[(ElemId, MemberForces)],
) -> HashMap<ElemId, Option<&(ElemId, MemberForces)>> {
    let mut rows = HashMap::with_capacity(forces.len());
    for row in forces {
        rows.entry(row.0)
            .and_modify(|r| *r = None)
            .or_insert(Some(row));
    }
    rows
}

impl App {
    pub(in crate::app) fn is_saved_steel_beam_target(
        model: &sepika_core::model::Model,
        id: ElemId,
    ) -> bool {
        model.element(id).is_some_and(|elem| {
            matches!(elem.kind, ElementKind::Beam | ElementKind::Brace { .. })
                && sepika_design_jp::MemberKind::try_of_element(elem, model)
                    == Ok(sepika_design_jp::MemberKind::Girder)
                && model.element_section(elem).is_some_and(|sec| {
                    sepika_design_jp::steel::is_symmetric_h_section(sec)
                        && sepika_core::structure_kind::structure_kind_of(
                            Some(sec),
                            model.element_material(elem).map(|mat| mat.category),
                        ) == sepika_core::structure_kind::StructureKind::S
                })
        })
    }

    pub(in crate::app) fn saved_steel_beam_input(&self) -> Result<SavedSteelBeamInput, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("鋼梁の保存解析結果がありません")?;
        let key = self
            .selected_design_source()
            .ok_or("鋼梁の解析結果の選択がありません")?;
        let response = match &key {
            ResultInputKey::Static(key) => unique_static_result(
                bundle
                    .statics
                    .iter()
                    .filter(move |(stored, _)| stored == key)
                    .map(|(_, r)| r),
            ),
            ResultInputKey::Combo(name) => unique_static_result(
                bundle
                    .combos
                    .iter()
                    .filter(move |(stored, _)| stored == name)
                    .map(|(_, r)| r),
            ),
            _ => unreachable!("静的荷重ケースまたは組合せのみ"),
        }?;
        let mut records = bundle
            .input_records
            .iter()
            .filter(|(stored, _)| *stored == key);
        let (_, bytes) = records
            .next()
            .ok_or("選択した解析結果の生成入力がありません")?;
        if records.next().is_some() {
            return Err("選択した解析結果の生成入力が重複しています".into());
        }
        self.require_result_input(key.clone())?;
        let recorded = decode_recorded_input(&key, bytes, None)?.model;
        let terms = match key {
            ResultInputKey::Static(StaticCaseKey::User(id)) => vec![(id, 1.0)],
            ResultInputKey::Static(StaticCaseKey::Seismic(dir)) => {
                use sepika_core::model::{LoadCaseKind, EX_CASE_NAME, EY_CASE_NAME};
                let name = match dir {
                    SeismicDir::X => EX_CASE_NAME,
                    SeismicDir::Y => EY_CASE_NAME,
                };
                let mut cases = recorded
                    .load_cases
                    .iter()
                    .filter(|case| case.name == name && case.kind == LoadCaseKind::Seismic);
                let case = cases.next().ok_or("生成入力に地震荷重ケースがありません")?;
                if cases.next().is_some() {
                    return Err("生成入力の地震荷重ケースが重複しています".into());
                }
                vec![(case.id, 1.0)]
            }
            ResultInputKey::Combo(name) => {
                let mut combos = recorded
                    .combinations
                    .iter()
                    .filter(|combo| combo.name == name);
                let combo = combos.next().ok_or("生成入力に荷重組合せがありません")?;
                if combos.next().is_some() {
                    return Err("生成入力の荷重組合せが重複しています".into());
                }
                sepika_core::load_combo::effective_combination_terms(combo, &recorded.load_cases)?
            }
            _ => unreachable!("静的荷重ケースまたは組合せのみ"),
        };
        let saved = index_member_rows(&response.member_forces);
        let displayed = index_member_rows(&bundle.member_forces);
        let row_error = |id| match (saved.get(&id), displayed.get(&id)) {
            (None, _) => Some("保存結果に鋼梁の解析断面力がありません"),
            (_, None) => Some("表示側に鋼梁の解析断面力がありません"),
            (Some(None), _) | (_, Some(None)) => {
                Some("鋼梁の解析断面力が重複し、一意の解析応答を確認できません")
            }
            (Some(Some(saved)), Some(Some(displayed))) => (!same_saved_member_forces(
                std::slice::from_ref(*saved),
                std::slice::from_ref(*displayed),
            ))
            .then_some(
                "表示断面力が選択した荷重状態の保存解析結果と一致しません。選び直してください",
            ),
        };
        let model = &self.core.model;
        let errors = model
            .elements
            .iter()
            .map(|elem| elem.id)
            .filter(|&id| Self::is_saved_steel_beam_target(model, id))
            .filter_map(|id| row_error(id).map(|reason| (id, reason)))
            .collect();
        Ok((terms, errors))
    }

    /// 選択対象の保存係数・種別による状態。単独ケースと組合せを区別する。
    pub fn selected_design_load_state(
        &self,
    ) -> Result<sepika_core::load_combo::DesignLoadState, String> {
        use sepika_core::load_combo::{case_design_state, combination_design_state};
        match self.core.scoped.last_static {
            Some(StaticKey::Combo(index)) => {
                let name = self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|r| r.combos.get(index))
                    .map(|(name, _)| name)
                    .ok_or("選択組合せの解析結果がありません")?;
                let mut combos = self
                    .core
                    .model
                    .combinations
                    .iter()
                    .filter(|c| &c.name == name);
                let combo = combos.next().ok_or("保存組合せがありません")?;
                if combos.next().is_some() {
                    return Err("同名組合せが複数あり対象が未判定です".into());
                }
                combination_design_state(combo, &self.core.model.load_cases)
            }
            Some(StaticKey::Case(key)) => {
                let id = match key {
                    StaticCaseKey::User(id) => Some(id),
                    StaticCaseKey::Seismic(dir) => self.seismic_case_id(dir),
                }
                .ok_or("荷重ケースの検定用途が未判定です")?;
                let case = self
                    .core
                    .model
                    .load_cases
                    .iter()
                    .find(|c| c.id == id)
                    .ok_or("荷重ケースがありません")?;
                case_design_state(case.kind)
            }
            None => Err("検定対象が選択されていません".into()),
        }
    }

    /// 解析結果の member_forces から検定結果を生成する。
    /// 危険断面位置（既定は柱フェイスと中央）の内力に対し、
    /// 材種・部材種別に応じた検定を適用する（令82条・各構造設計規準準拠）。
    /// 節点芯は剛域が有る場合は検定対象外。
    ///
    /// - 部材種別は断面用途と解析結果に基づいて扱う。
    /// - せん断スパン比 M/(Q·d) 用の代表値は、モーメントが最大となる
    ///   検定位置の値を採用する方針で部材単位に求める。
    /// - 柱は軸力＋二軸曲げ（n, my, mz）を検定に渡す。
    /// - 検定器は構造種別（`sepika_core::structure_kind`）で選択する。
    /// - 床板の設計自重が計算不可の場合は理由を通知し、既存の検定結果を消去する。
    pub fn run_design_check(&mut self) {
        self.run_design_check_with_gravity(|model, lc| {
            sepika_job::compute::compute_linear_static(model.clone(), lc).ok()
        });
    }

    pub(in crate::app) fn run_design_check_with_gravity(
        &mut self,
        solve_gravity: impl FnMut(
            &sepika_core::model::Model,
            sepika_core::ids::LoadCaseId,
        ) -> Option<sepika_solver::statics::linear::StaticOnce>,
    ) {
        self.retain_study_view_references();
        if self.core.scoped.staleness.results_stale && self.reject_unsupported_panel_results(false)
        {
            return;
        }
        let frame_design_requested = self.core.scoped.last_static.is_some()
            || self.core.scoped.results.as_ref().is_some_and(|r| {
                !r.member_forces.is_empty()
                    || !r.panel_moments.is_empty()
                    || !r.joint_checks.is_empty()
            });
        self.core.scoped.staleness.design_stale = true;
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.clear_design_results();
        }
        if frame_design_requested {
            if let Err(reason) = self.core.model.validate_local_frames() {
                self.report_error(reason);
                return;
            }
        }
        if frame_design_requested {
            if let Err(reason) = sepika_design_jp::validate_model_steel_inputs(&self.core.model) {
                self.report_error(reason);
                return;
            }
        }
        if let Err(reason) = self.apply_rigid_zones_for_analysis() {
            self.report_error(reason);
            return;
        }
        let has_frame_forces = self
            .core
            .scoped
            .results
            .as_ref()
            .is_some_and(|r| !r.member_forces.is_empty() || !r.panel_moments.is_empty());
        if has_frame_forces || self.core.scoped.last_static.is_some() {
            if let Err(reason) = self.require_selected_static_input() {
                self.report_error(reason);
                return;
            }
        }
        let floor_supports = match sepika_design_jp::floor::check_floor_supports(&self.core.model) {
            Ok(supports) => supports,
            Err(error) => {
                self.report_error(error);
                return;
            }
        };
        let state = self.selected_design_load_state();
        if let Ok(state) = state {
            self.core.design_term = match state.duration {
                sepika_core::load_combo::LoadDuration::Long => LoadTerm::Long,
                sepika_core::load_combo::LoadDuration::Short => LoadTerm::Short,
            };
        }
        self.core
            .scoped
            .results
            .get_or_insert_with(ResultsBundle::default);
        let results = self.core.scoped.results.as_ref().unwrap();
        let selected_combo_name = match self.core.scoped.last_static {
            Some(StaticKey::Combo(index)) => {
                results.combos.get(index).map(|(name, _)| name.as_str())
            }
            _ => None,
        };
        let load_terms = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => match key {
                StaticCaseKey::User(id) => Some(vec![(id, 1.0)]),
                StaticCaseKey::Seismic(dir) => self.seismic_case_id(dir).map(|id| vec![(id, 1.0)]),
            },
            Some(StaticKey::Combo(_)) => selected_combo_name.and_then(|name| {
                let combo = self
                    .core
                    .model
                    .combinations
                    .iter()
                    .find(|c| c.name == name)?;
                sepika_core::load_combo::effective_combination_terms(
                    combo,
                    &self.core.model.load_cases,
                )
                .ok()
            }),
            None => None,
        };
        let wall_case = match self.core.scoped.last_static {
            Some(StaticKey::Case(StaticCaseKey::User(id))) => format!("case:{}", id.0),
            Some(StaticKey::Case(key)) => format!("case:{key:?}"),
            Some(StaticKey::Combo(idx)) => results
                .combos
                .get(idx)
                .map(|(name, _)| format!("combo:{idx}:{name}"))
                .unwrap_or_else(|| format!("combo:{idx}")),
            None => "未選択".into(),
        };
        let selected_response = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => results
                .statics
                .iter()
                .find(|(stored_key, _)| *stored_key == key)
                .map(|(_, response)| response),
            Some(StaticKey::Combo(index)) => {
                results.combos.get(index).map(|(_, response)| response)
            }
            None => None,
        };
        let report = if frame_design_requested {
            let input = MemberDesignInput {
                state,
                term: self.core.design_term,
                selected_combo_name,
                load_terms: load_terms.as_deref(),
                wall_case: &wall_case,
                selected_response,
                member_forces: &results.member_forces,
                panel_moments: &results.panel_moments,
                steel_beam_input: self.saved_steel_beam_input(),
            };
            match check_members(
                &self.core.model,
                &self.core.analysis_cfg,
                input,
                solve_gravity,
            ) {
                Ok(report) => report,
                Err(reason) => {
                    self.report_error(reason);
                    return;
                }
            }
        } else {
            sepika_design_jp::MemberDesignCheckReport::default()
        };
        let joint_checks = report
            .joint_checks
            .into_iter()
            .map(|(node, label, outcome)| JointCheck {
                node,
                label,
                outcome,
            })
            .collect();
        let (beam_checks, slab_checks, support_errors) = match floor_supports.design() {
            Ok(checks) => checks,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        };

        let member_checks = group_member_checks(report.member_checks);

        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.member_checks = member_checks;
            bundle.rc_column_ductility_advisories = report.rc_column_ductility_advisories;
            bundle.joint_checks = joint_checks;
            bundle.wall_checks = report.wall_checks;
            bundle.beam_checks = beam_checks;
            bundle.slab_checks = slab_checks;
            bundle.design_contract_version =
                Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION);
            self.core.scoped.staleness.design_stale = false;
            self.clear_result_contract_notice();
        }
        self.record_design_input();
        if !support_errors.is_empty() {
            self.report_error(format!("床板・小梁検定: {}", support_errors.join(" / ")));
        }
    }
}
