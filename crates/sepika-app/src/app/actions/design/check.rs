use super::super::*;

use crate::app::result_validity::decode_recorded_input;
use sepika_job::member_design::{
    check_floor, check_frames, prepare_design, DesignLoad, DesignTargets, SavedSteelBeamInput,
    VerifiedFrame,
};
use sepika_solver::statics::linear::StaticOnce;

#[cfg(test)]
use sepika_job::member_design::MemberDesignLoad;
use std::borrow::Cow;
type RecordedModels =
    std::collections::HashMap<*const Vec<u8>, Result<sepika_core::model::Model, String>>;
type VerifiedInputs = Vec<(bool, Option<u64>, std::sync::Arc<Vec<u8>>)>;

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

impl StaticCaseKey {
    pub(crate) fn design_load(self) -> DesignLoad {
        match self {
            Self::User(id) => DesignLoad::Case(id),
            Self::Seismic(dir) => DesignLoad::Seismic(dir),
        }
    }
}

impl ModelScoped {
    fn selected_design_load(&self) -> Result<DesignLoad, String> {
        match self.last_static {
            Some(StaticKey::Case(key)) => Ok(key.design_load()),
            Some(StaticKey::Combo(index)) => self
                .results
                .as_ref()
                .and_then(|r| r.combos.get(index))
                .map(|(_, c)| DesignLoad::Combination(c.id))
                .ok_or_else(|| "選択組合せの解析結果がありません".into()),
            None => Err("検定対象が選択されていません".into()),
        }
    }
}

impl App {
    pub(in crate::app) fn verified_response(
        &self,
        key: &ResultInputKey,
    ) -> Result<Cow<'_, StaticOnce>, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        match key {
            ResultInputKey::Static(key) => self.unique_case(*key).map(Cow::Borrowed),
            ResultInputKey::Combo(id) => {
                let i = bundle
                    .combos
                    .iter()
                    .position(|(_, c)| c.id == *id)
                    .ok_or("選択組合せの解析結果がありません")?;
                if self.core.scoped.last_static == Some(StaticKey::Combo(i)) {
                    bundle.combined(i).map(Cow::Borrowed)
                } else {
                    bundle.combos[i].1.compose(bundle).map(Cow::Owned)
                }
            }
            _ => Err("架構の検定対象が不正です".into()),
        }
    }

    pub(in crate::app) fn saved_steel_beam_input(
        &self,
        key: &ResultInputKey,
        response: &StaticOnce,
        models: &mut RecordedModels,
    ) -> Result<SavedSteelBeamInput, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("鋼梁の保存解析結果がありません")?;
        let bytes = bundle.unique_input(key)?;
        let recorded = models
            .entry(std::sync::Arc::as_ptr(bytes))
            .or_insert_with(|| decode_recorded_input(key, bytes, None).map(|r| r.model))
            .as_ref()
            .map_err(Clone::clone)?;
        self.source_load(key)?
            .saved_steel_beam_input(&self.core.model, recorded, response)
    }

    /// 保存された検定詳細の荷重状態。応力図の選択には依存しない。
    pub fn selected_design_load_state(
        &self,
    ) -> Result<sepika_core::load_combo::DesignLoadState, String> {
        self.current_design_results()
            .and_then(|b| b.design_rows.get(b.row_index()?))
            .and_then(|r| r.state)
            .ok_or_else(|| "検定の荷重状態が未判定です".into())
    }

    /// 直前の検定範囲で再検定する。一括検定の範囲は応力図の選択に依存しない。
    pub fn run_design_check(&mut self) {
        let previous = self.core.scoped.results.as_ref();
        let targets = if previous.is_some_and(|b| b.check_all_combinations)
            && !self.core.model.combinations.is_empty()
        {
            Some(DesignTargets::All)
        } else {
            previous
                .and_then(|b| b.design_rows.first())
                .map(|r| r.source)
                .or_else(|| self.core.scoped.selected_design_load().ok())
                .map(|target| DesignTargets::Single(target, self.core.design_term))
        };
        self.run_design_check_using(targets, None);
    }

    pub(in crate::app) fn run_design_check_using_single(&mut self) {
        let targets = self
            .core
            .scoped
            .selected_design_load()
            .ok()
            .map(|target| DesignTargets::Single(target, self.core.design_term));
        self.run_design_check_using(targets, None);
    }

    /// 登録した組合せを保存応答で検定する。応答不足も対象一覧に残す。
    pub fn run_all_design_checks(&mut self) {
        if self.core.model.combinations.is_empty() {
            self.run_design_check_using_single();
        } else {
            self.run_design_check_using(Some(DesignTargets::All), None);
        }
    }

    /// 検定の荷重項に対応する一意かつ現入力と一致する保存応答を返す。
    pub fn design_case_response(
        &self,
        id: sepika_core::ids::LoadCaseId,
    ) -> Result<&StaticOnce, String> {
        let key = self
            .standard_lateral_case(id)
            .unwrap_or(StaticCaseKey::User(id));
        self.require_result_input(ResultInputKey::Static(key))?;
        self.core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?
            .unique_input(&ResultInputKey::Static(key))?;
        self.unique_case(key)
    }

    fn unique_case(&self, key: StaticCaseKey) -> Result<&StaticOnce, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        Ok(unique_static_result(
            bundle
                .statics
                .iter()
                .filter(|(k, _)| *k == key)
                .map(|(_, r)| r),
        )?)
    }

    pub(in crate::app) fn check_combination_terms(
        &self,
        id: &sepika_core::ids::LoadCombinationId,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<(), String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        let mut rows = bundle.combos.iter().filter(|(_, c)| &c.id == id);
        let (_, combo) = rows.next().ok_or("選択組合せの解析結果がありません")?;
        if rows.next().is_some() {
            return Err("選択した荷重状態の保存解析結果が重複しています".into());
        }
        if combo.terms.iter().copied().ne(self.static_terms(terms)) {
            return Err("組合せの保存ケース・係数が現在の荷重項と一致しません".into());
        }
        Ok(())
    }

    pub(in crate::app) fn verified_design_cases(
        &self,
        key: &ResultInputKey,
        checked: &mut VerifiedInputs,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<Vec<(LoadCaseId, &StaticOnce)>, String> {
        if let ResultInputKey::Combo(id) = key {
            self.check_combination_terms(id, terms)?;
        }
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        let mut verify = |key: &ResultInputKey| -> Result<(), String> {
            let bytes = bundle.unique_input(key).map_err(|reason| {
                self.require_input_record(key.clone())
                    .err()
                    .unwrap_or(reason)
            })?;
            let period = self
                .result_generation_period(key, self.core.analysis_cfg)
                .map(f64::to_bits);
            if !checked.iter().any(|(case, p, other)| {
                *case == matches!(key, ResultInputKey::Static(_))
                    && *p == period
                    && std::sync::Arc::ptr_eq(other, bytes)
            }) {
                self.require_input_record(key.clone())?;
                checked.push((
                    matches!(key, ResultInputKey::Static(_)),
                    period,
                    bytes.clone(),
                ));
            }
            Ok(())
        };
        verify(key)?;
        let mut cases = Vec::with_capacity(terms.len());
        for &(id, _) in terms {
            let case = self
                .standard_lateral_case(id)
                .unwrap_or(StaticCaseKey::User(id));
            let input_key = ResultInputKey::Static(case);
            verify(&input_key).map_err(|reason| format!("荷重ケース {}: {reason}", id.0))?;
            let response = self
                .unique_case(case)
                .map_err(|reason| format!("荷重ケース {}: {reason}", id.0))?;
            cases.push((id, response));
        }
        Ok(cases)
    }

    #[cfg(test)]
    pub(in crate::app) fn run_design_check_with_gravity(
        &mut self,
        mut gravity: impl FnMut(
            &sepika_core::model::Model,
            sepika_core::ids::LoadCaseId,
        ) -> Option<StaticOnce>,
    ) {
        let model = &self.core.model;
        let load = MemberDesignLoad::resolve(
            model,
            self.core.scoped.selected_design_load(),
            self.core.design_term,
        );
        let responses: Vec<_> =
            sepika_design_jp::design_load::design_gravity_terms(model, load.terms())
                .into_iter()
                .filter_map(|(id, _)| Some((id, gravity(model, id)?)))
                .collect();
        let targets = self
            .core
            .scoped
            .selected_design_load()
            .ok()
            .map(|target| DesignTargets::Single(target, self.core.design_term));
        self.run_design_check_using(targets, Some(&responses));
    }

    fn check_saved_frames(
        &self,
        targets: DesignTargets,
        override_cases: Option<&[(LoadCaseId, StaticOnce)]>,
    ) -> Vec<DesignCheck> {
        let mut checked = Vec::new();
        let mut models = RecordedModels::new();
        let model = &self.core.model;
        let steel = model
            .elements
            .iter()
            .any(|elem| sepika_design_jp::steel::is_saved_steel_beam_target(model, elem.id));
        check_frames(model, &self.core.analysis_cfg, targets, |source, terms| {
            let source = ResultInputKey::from(source);
            let mut cases = self.verified_design_cases(&source, &mut checked, terms)?;
            if let Some(rows) = override_cases {
                cases = rows.iter().map(|(id, r)| (*id, r)).collect();
            }
            let selected = self.verified_response(&source)?;
            let steel_beam_input = if steel {
                self.saved_steel_beam_input(&source, &selected, &mut models)
            } else {
                Ok((terms.to_vec(), Default::default()))
            };
            Ok(VerifiedFrame {
                selected,
                cases,
                steel_beam_input,
            })
        })
    }

    fn run_design_check_using(
        &mut self,
        targets: Option<DesignTargets>,
        override_cases: Option<&[(sepika_core::ids::LoadCaseId, StaticOnce)]>,
    ) {
        if self.core.scoped.staleness.results_stale && self.reject_unsupported_panel_results(false)
        {
            return;
        }
        let batch = matches!(targets, Some(DesignTargets::All));
        let frame_design_requested = targets.is_some()
            || self.core.scoped.last_static.is_some()
            || self
                .core
                .scoped
                .results
                .as_ref()
                .is_some_and(|r| !r.joint_checks.is_empty());
        if targets.is_none() && frame_design_requested && self.core.scoped.last_static.is_none() {
            self.report_error("参照解析結果の選択がありません。解析を再実行してください。");
            return;
        }
        self.core.scoped.staleness.design_stale = true;
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.check_all_combinations = batch;
            bundle.clear_design_results();
        }
        match prepare_design(&mut self.core.model, frame_design_requested) {
            Ok(panels) => self.core.scoped.generated_panels = panels,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        }
        let (beam_checks, slab_checks, support_errors) = match check_floor(&self.core.model) {
            Ok(checks) => checks,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        };
        let source = self.selected_design_source();
        let mut unassigned = FrameChecks::default();
        let rows = targets
            .map(|target| self.check_saved_frames(target, override_cases))
            .unwrap_or_default();
        let mut detail_index = None;
        if batch {
            detail_index = rows
                .iter()
                .position(|row| row.checks().is_some() && Some(row.source.into()) == source)
                .or_else(|| rows.iter().position(|row| row.checks().is_some()));
            if detail_index.is_none() {
                unassigned.joint_checks = self.panel_issues();
            }
            if let Some(term) = detail_index.and_then(|i| rows[i].term()) {
                self.core.design_term = term;
            }
        } else if !rows.is_empty() {
            if let Some(term) = rows[0].term() {
                self.core.design_term = term;
            }
            match &rows[0].status {
                CheckStatus::DisplayOnly => {
                    self.report_notice("表示専用の組合せは断面検定対象外です".to_string());
                    return;
                }
                CheckStatus::Failed(reason) => {
                    self.report_error(reason.clone());
                    return;
                }
                CheckStatus::Checked(_) => {}
            }
        } else if frame_design_requested {
            self.report_error("選択した荷重状態の保存解析結果がありません");
            return;
        }
        let bundle = self
            .core
            .scoped
            .results
            .get_or_insert_with(ResultsBundle::default);
        bundle.check_all_combinations = batch;
        bundle.unassigned = unassigned;
        bundle.design_rows = rows;
        bundle.detail_index = detail_index;
        bundle.beam_checks = beam_checks;
        bundle.slab_checks = slab_checks;
        bundle.design_contract_version =
            Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION);
        self.core.scoped.staleness.design_stale = false;
        self.clear_result_contract_notice();
        self.record_design_input();
        if batch {
            let bundle = self.core.scoped.results.as_ref().unwrap();
            let env = bundle.envelope(CheckScope::All, sepika_design_jp::CheckRatioFilter::Max);
            let value = env
                .overall
                .governing
                .map(|g| {
                    format!(
                        "　算定済み最大 {:.4}　{}　{}　{}",
                        g.component.ratio,
                        g.target.label(),
                        g.component.kind.label(),
                        bundle.check_name(g.index)
                    )
                })
                .unwrap_or_default();
            self.report_info(format!(
                "主架構の断面検定　対象 {} 組合せ　{}{value}",
                env.included,
                env.overall.verdict()
            ));
        }
        if !support_errors.is_empty() {
            self.report_error(format!("床板・小梁検定: {}", support_errors.join(" / ")));
        }
    }
}
