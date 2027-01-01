use super::super::*;

use sepika_job::member_design::{
    check_floor, check_frames, prepare_design, DesignLoad, DesignTargets, VerifiedFrame,
};
use sepika_solver::statics::linear::StaticOnce;

#[cfg(test)]
use sepika_job::member_design::MemberDesignLoad;
use std::borrow::Cow;

#[derive(Default)]
pub(in crate::app) struct VerifiedInputs<'a> {
    pub(in crate::app) records: Vec<(Option<u64>, &'a std::sync::Arc<Vec<u8>>)>,
    cases: std::collections::HashMap<LoadCaseId, &'a StaticOnce>,
}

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
    pub(in crate::app) fn selected_design_load(&self) -> Result<DesignLoad, String> {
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
    pub(in crate::app) fn restored_response(
        &self,
        key: &ResultInputKey,
    ) -> Result<Cow<'_, StaticOnce>, String> {
        match key {
            ResultInputKey::Static(key) => self.unique_case(*key).map(Cow::Borrowed),
            ResultInputKey::Combo(id) => {
                let bundle = self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .ok_or("保存解析結果がありません")?;
                self.design_combination(bundle.recorded_combination_index(*id)?, &[])
            }
            _ => Err("架構の検定対象が不正です".into()),
        }
    }

    fn design_combination(
        &self,
        i: usize,
        cases: &[(LoadCaseId, &StaticOnce)],
    ) -> Result<Cow<'_, StaticOnce>, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        let combo = &bundle.combos[i].1;
        if let Some(response) = combo.cached_response() {
            Ok(Cow::Borrowed(response))
        } else if self.core.scoped.last_static == Some(StaticKey::Combo(i)) {
            bundle.combined(i).map(Cow::Borrowed)
        } else if cases.is_empty() {
            combo.compose(bundle).map(Cow::Owned)
        } else {
            let sources: Vec<_> = cases
                .iter()
                .zip(&combo.terms)
                .map(|(&(_, response), &(_, factor))| (response, factor))
                .collect();
            sepika_job::static_analysis::compose_verified_response(&sources).map(Cow::Owned)
        }
    }

    /// 現入力との照合後に検定詳細の荷重状態を返す。荷重状態が未判定でも検定結果は有効な場合がある。
    pub fn design_input_with_load_state(
        &self,
    ) -> Result<Option<sepika_design_jp::design_load::DesignLoadState>, String> {
        self.require_design_input()?;
        Ok(self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|b| b.design_rows.get(b.row_index()?))
            .and_then(|r| r.state))
    }

    /// 保存された検定詳細の荷重状態。応力図の選択には依存しない。
    pub fn selected_design_load_state(
        &self,
    ) -> Result<sepika_design_jp::design_load::DesignLoadState, String> {
        self.design_input_with_load_state()?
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
        let key = self.static_case_key(id);
        self.require_result_input(ResultInputKey::Static(key))?;
        self.core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?
            .unique_input(&ResultInputKey::Static(key))?;
        self.unique_case(key)
    }

    pub(in crate::app) fn unique_case(&self, key: StaticCaseKey) -> Result<&StaticOnce, String> {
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

    pub(in crate::app) fn verified_design_cases<'a>(
        &'a self,
        key: &ResultInputKey,
        checked: &mut VerifiedInputs<'a>,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<Option<usize>, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("保存解析結果がありません")?;
        let index = if let ResultInputKey::Combo(id) = key {
            let i = bundle.recorded_combination_index(*id)?;
            if bundle.combos[i]
                .1
                .terms
                .iter()
                .copied()
                .ne(self.static_terms(terms))
            {
                return Err("組合せの保存ケース・係数が現在の荷重項と一致しません".into());
            }
            Some(i)
        } else {
            None
        };
        let mut verify = |key: &ResultInputKey| -> Result<(), String> {
            let bytes = bundle.unique_input(key).map_err(|reason| {
                self.require_input_record(key.clone())
                    .err()
                    .unwrap_or(reason)
            })?;
            let period = self
                .result_generation_period(key, self.core.analysis_cfg)
                .map(f64::to_bits);
            if !checked
                .records
                .iter()
                .any(|(p, other)| *p == period && std::sync::Arc::ptr_eq(other, bytes))
            {
                self.require_input_record(key.clone())?;
                checked.records.push((period, bytes));
            }
            Ok(())
        };
        verify(key)?;
        for &(id, factor) in terms {
            use std::collections::hash_map::Entry;
            let response = match checked.cases.entry(id) {
                Entry::Occupied(row) => *row.get(),
                Entry::Vacant(row) => {
                    let case = self.static_case_key(id);
                    let response = verify(&ResultInputKey::Static(case))
                        .and_then(|()| self.unique_case(case))
                        .map_err(|reason| format!("荷重ケース {}: {reason}", id.0))?;
                    row.insert(response);
                    response
                }
            };
            if factor != 0.0 && response.disp.len() != self.core.model.nodes.len() {
                return Err(format!(
                    "荷重ケース {}: 節点変位の数がモデルと一致しません",
                    id.0
                ));
            }
        }
        Ok(index)
    }

    pub(in crate::app) fn verified_design_frame<'a>(
        &'a self,
        key: &ResultInputKey,
        checked: &mut VerifiedInputs<'a>,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<VerifiedFrame<'a>, String> {
        let index = self.verified_design_cases(key, checked, terms)?;
        let cases: Vec<_> = terms
            .iter()
            .map(|&(id, _)| (id, checked.cases[&id]))
            .collect();
        let selected = match (index, cases.as_slice()) {
            (Some(i), _) => self.design_combination(i, &cases)?,
            (None, [(_, response)]) => Cow::Borrowed(*response),
            (None, _) => self.restored_response(key)?,
        };
        Ok(VerifiedFrame { selected, cases })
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
        let mut checked = VerifiedInputs::default();
        let model = &self.core.model;
        check_frames(model, &self.core.analysis_cfg, targets, |source, terms| {
            let source = ResultInputKey::from(source);
            let mut frame = self.verified_design_frame(&source, &mut checked, terms)?;
            if let Some(rows) = override_cases {
                frame.cases = rows.iter().map(|(id, r)| (*id, r)).collect();
            }
            Ok(frame)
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
        self.clear_attempt(&DiagnosticScope::Design);
        self.clear_attempt(&DiagnosticScope::Floor);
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
            self.calculation_error(
                DiagnosticScope::Design,
                "参照解析結果の選択がありません。解析を再実行してください。",
            );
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
                self.calculation_error(DiagnosticScope::Design, reason);
                return;
            }
        }
        let (beam_checks, slab_checks, support_errors) = match check_floor(&self.core.model) {
            Ok(checks) => checks,
            Err(reason) => {
                self.calculation_error(DiagnosticScope::Design, reason);
                return;
            }
        };

        let rows = targets
            .map(|target| self.check_saved_frames(target, override_cases))
            .unwrap_or_default();
        self.finish_design(
            batch,
            frame_design_requested,
            rows,
            (beam_checks, slab_checks, support_errors),
        );
    }

    pub(in crate::app) fn finish_design(
        &mut self,
        batch: bool,
        frame_design_requested: bool,
        rows: Vec<DesignCheck>,
        floor: sepika_design_jp::floor::FloorDesignChecks,
    ) {
        let (beam_checks, slab_checks, support_errors) = floor;
        let source = self.selected_design_source();
        let mut unassigned = FrameChecks::default();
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
                    self.record_attempt(
                        DiagnosticScope::Design,
                        Diagnostic::new(
                            "D09013",
                            DiagSeverity::Info,
                            "表示専用の組合せは断面検定対象外です",
                        ),
                    );
                    self.report_notice("表示専用の組合せは断面検定対象外です".to_string());
                    return;
                }
                CheckStatus::Failed(reason) => {
                    self.calculation_error(DiagnosticScope::Design, reason.clone());
                    return;
                }
                CheckStatus::Checked(_) => {}
            }
        } else if frame_design_requested {
            self.calculation_error(
                DiagnosticScope::Design,
                "選択した荷重状態の保存解析結果がありません",
            );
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
            let (included, overall) = sepika_design_jp::design_batch::Envelope::batch_overview(
                &bundle.design_rows,
                |_| {},
            );
            let value = overall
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
                "主架構の断面検定　対象 {included} 組合せ　{}{value}",
                overall.verdict()
            ));
        }
        if !support_errors.is_empty() {
            let reason = format!("床板・小梁検定: {}", support_errors.join(" / "));
            self.calculation_error(DiagnosticScope::Floor, reason);
        }
    }
}
