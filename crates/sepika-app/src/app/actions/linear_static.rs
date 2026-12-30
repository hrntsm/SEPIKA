//! 線形静的解析（荷重ケース・組合せ・一括・地震静的）と結果の表示切替。

use super::*;
use sepika_job::static_analysis::{
    available_combination_terms, compute_static_all, CombinationJob, StaticFailure,
};

fn store_combination(
    bundle: &mut ResultsBundle,
    model: &sepika_core::model::Model,
    mut res: StoredCombination,
    input: std::sync::Arc<Vec<u8>>,
    reference: crate::app::references::InputReference,
) -> Option<usize> {
    let id = res.id;
    let Ok(combo) = sepika_core::load_combo::combination(model, id) else {
        return None;
    };
    bundle.record_scoped_input(ResultInputKey::Combo(id), input, reference);
    bundle.record_layout(
        model,
        ResultInputKey::Combo(id),
        &res.terms,
        res.prepare_response(bundle),
    );
    let mut label = combo.name.clone();
    res.update_label(&mut label, crate::app::combination_label(model, combo));
    let pos = match bundle.combos.iter().position(|(_, c)| c.id == id) {
        Some(pos) => {
            bundle.combos[pos] = (label, res);
            pos
        }
        None => {
            bundle.combos.push((label, res));
            bundle.combos.len() - 1
        }
    };

    Some(pos)
}

impl App {
    pub(in crate::app) fn static_case_key(&self, id: LoadCaseId) -> StaticCaseKey {
        self.standard_lateral_case(id)
            .unwrap_or(StaticCaseKey::User(id))
    }

    pub(in crate::app) fn static_terms<'a>(
        &'a self,
        terms: &'a [(LoadCaseId, f64)],
    ) -> impl Iterator<Item = (StaticCaseKey, f64)> + 'a {
        terms.iter().map(|&(id, k)| (self.static_case_key(id), k))
    }

    fn static_input(
        &self,
        key: ResultInputKey,
        inputs: &mut std::collections::HashMap<Option<u64>, std::sync::Arc<Vec<u8>>>,
    ) -> std::sync::Arc<Vec<u8>> {
        let period = self
            .result_generation_period(&key, self.core.analysis_cfg)
            .map(f64::to_bits);
        inputs
            .entry(period)
            .or_insert_with(|| std::sync::Arc::new(self.result_input(&key)))
            .clone()
    }

    pub(super) fn refresh_edited_combinations(&mut self) -> bool {
        let Some(bundle) = self.core.scoped.results.as_ref() else {
            return false;
        };
        if self.core.scoped.staleness.results_stale || bundle.statics.is_empty() {
            return false;
        }
        let mut checked = Default::default();
        let mut available = Vec::new();
        for (key, _) in bundle.statics.iter() {
            if self
                .verified_design_cases(&ResultInputKey::Static(*key), &mut checked, &[])
                .is_err()
                || available.contains(key)
            {
                return false;
            }
            available.push(*key);
        }
        let model = &self.core.model;
        let mut inputs: std::collections::HashMap<_, _> = checked
            .records
            .iter()
            .map(|(period, bytes)| (*period, (*bytes).clone()))
            .collect();
        let mut rows = Vec::new();
        for combo in &model.combinations {
            let id = combo.id;
            let Ok(terms) = available_combination_terms(model, id, |case| {
                available.contains(&self.static_case_key(case))
            }) else {
                continue;
            };
            let input = self.static_input(ResultInputKey::Combo(id), &mut inputs);
            rows.push((
                StoredCombination::new(id, self.static_terms(&terms).collect()),
                input,
            ));
        }
        let excluded = bundle
            .combos
            .iter()
            .filter(|(_, combo)| !rows.iter().any(|(c, _)| c.id == combo.id))
            .map(|(_, c)| c.id)
            .collect();
        self.remove_excluded_static_results(&(Vec::new(), excluded));
        let reference = self.input_reference();
        let bundle = self.core.scoped.results.as_mut().unwrap();
        for (row, input) in rows {
            let key = ResultInputKey::Combo(row.id);
            if let Some(index) = bundle.recorded_combination_index(row.id).ok().filter(|&i| {
                bundle.combos[i].1.terms == row.terms
                    && bundle
                        .unique_input(&key)
                        .is_ok_and(|previous| **previous == *input)
            }) {
                let combo = sepika_core::load_combo::combination(&self.core.model, row.id).unwrap();
                let (name, stored) = &mut bundle.combos[index];
                stored.update_label(name, crate::app::combination_label(&self.core.model, combo));
                continue;
            }
            store_combination(bundle, &self.core.model, row, input, reference.clone());
        }
        bundle.prepare_combination_responses();
        true
    }

    /// 線形静的解析を実行し、結果を `self.core.scoped.results` に格納する。
    /// 指定した荷重ケースが存在しない場合はエラーメッセージをセット。
    ///
    /// 解析に先立って準備計算（`ensure_preparation`）を実行する。剛域を反映し、
    /// スラブ荷重・躯体自重を「DL」等の標準ケースへ、階が定義済みなら
    /// 地震荷重を「EX」「EY」ケースへ同期する（モデル・関連設定が前回同期時から
    /// 変わっていなければ荷重の再計算は丸ごとスキップする）。
    pub fn run_linear_static(&mut self, lc: LoadCaseId) {
        let ready = self.begin_analysis();
        self.invalidate_missing_lateral_results(&[lc]);
        if !ready {
            self.invalidate_static_cases(&[lc]);
            return;
        }
        let key = self.static_case_key(lc);
        let res = sepika_job::compute::compute_linear_static(self.core.model.clone(), lc)
            .map_err(|e| e.to_string());
        self.apply_static_case_result(key, res);
    }

    /// `StaticCaseKey` で区別される単一荷重ケースの静的解析結果の共通適用。
    /// bundle への格納・last_static 設定・staleness.mark_fresh・design_check の
    /// 実行はいずれも `run_linear_static`/`run_seismic` で同一のため、
    /// ここへ集約し同期版・バックグラウンドジョブ双方から使う。
    pub(super) fn apply_static_case_result(
        &mut self,
        key: StaticCaseKey,
        res: Result<sepika_solver::statics::linear::StaticOnce, String>,
    ) {
        let input_key = ResultInputKey::Static(key);
        let input = self.result_input(&input_key);
        match res {
            Ok(res) => {
                self.clear_attempt(&DiagnosticScope::Static(key));
                let mut bundle = self.take_results_for_analysis();
                bundle.record_scoped_input(input_key, input, self.result_source_reference());
                bundle.record_static_case(&self.core.model, key, &res);

                let statics = bundle.statics_mut();
                statics.retain(|(id, _)| *id != key);
                statics.push((key, res));
                bundle.prepare_combination_responses();
                self.core.scoped.results = Some(bundle);
                if matches!(key, StaticCaseKey::Seismic(_)) {
                    self.record_story_metrics();
                }
                self.core.scoped.last_static = Some(StaticKey::Case(key));
                self.notify(Change::StaticSelected(StaticKey::Case(key)));
                self.core.scoped.staleness.mark_fresh();
                self.run_design_check_using_single();
            }
            Err(e) => {
                self.invalidate_static_key(key);
                self.calculation_error(DiagnosticScope::Static(key), e);
            }
        }
    }

    /// 準備計算が自動生成する標準ケース（EX/EY）のうち、どれに当たるかを
    /// 荷重ケース名と種別から判別する。専用の結果キー
    /// （[`StaticCaseKey::Seismic`]）を持つケースであり、
    /// 剛心の精算・保有水平耐力の判定などがその結果を参照する。
    pub(crate) fn standard_lateral_case(&self, lc: LoadCaseId) -> Option<StaticCaseKey> {
        SeismicDir::from_standard_case(self.core.model.load_case(lc)?).map(StaticCaseKey::Seismic)
    }

    /// 荷重ケース 1 つの静的解析をバックグラウンドで実行する。
    ///
    /// 標準の水平力ケース（EX/EY）は、同期済み荷重ケースを解き、結果を方向別の
    /// `StaticCaseKey::Seismic` へ格納する（剛心の精算・保有水平耐力の
    /// 判定がこのキーを参照するため）。それ以外は線形静的解析として
    /// `StaticCaseKey::User` へ格納する。
    pub fn start_load_case_job(&mut self, lc: LoadCaseId) {
        match self.standard_lateral_case(lc) {
            Some(StaticCaseKey::Seismic(dir)) => self.start_seismic_job(dir),
            _ => self.start_linear_static_job(lc),
        }
    }

    /// 線形静的解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_linear_static_job(&mut self, lc: LoadCaseId) {
        let ready = self.begin_analysis_job();
        if self.core.scoped.job.is_none() {
            self.invalidate_missing_lateral_results(&[lc]);
        }
        if !ready {
            if self.core.scoped.job.is_none() {
                self.invalidate_static_cases(&[lc]);
            }
            return;
        }
        let model = self.core.model.clone();
        let key = self.static_case_key(lc);
        self.spawn_analysis_job(AnalysisJobKind::LinearStatic, move || {
            JobResult::StaticCase {
                key,
                res: Box::new(Self::run_compute(|| {
                    sepika_job::compute::compute_linear_static(model, lc).map_err(|e| e.to_string())
                })),
            }
        });
    }

    /// 静的解析の単体実行（解析パネル「▶ 単体実行」の入口）をバックグラウンドで
    /// 実行する。
    ///
    /// 荷重ケース単体・荷重組合せのどちらも同じ導線で実行する。求解の最小単位は
    /// 荷重ケースであり、荷重組合せは参照する荷重ケースを解いてからその線形和として
    /// 組み立てる（重ね合わせの原理。`Analysis::linear_combination`）。
    pub fn start_static_target_job(&mut self, target: StaticTarget) {
        match target {
            StaticTarget::Case(lc) => self.start_load_case_job(lc),
            StaticTarget::Combo(index) => self.start_combination_job(index),
        }
    }

    /// [`Self::start_static_target_job`] の同期版（解き終わるまで戻らない）。
    /// 振り分け先は同じで、標準の水平力ケース（EX/EY）は方向別の結果キーへ
    /// 格納する（`start_load_case_job` と同じ規約）。
    pub fn run_static_target(&mut self, target: StaticTarget) {
        match target {
            StaticTarget::Case(lc) => match self.standard_lateral_case(lc) {
                Some(StaticCaseKey::Seismic(dir)) => self.run_seismic(dir),
                _ => self.run_linear_static(lc),
            },
            StaticTarget::Combo(index) => self.run_combination(index),
        }
    }

    /// 組合せに必要な荷重ケースを解析し、各応答と組合せの実効係数を記録する。
    /// 指定インデックスの荷重組合せが存在しない場合はエラーメッセージをセット。
    ///
    /// 求解は参照する荷重ケース単体で行い、組合せの結果はその線形和として
    /// 組み立てる（`Analysis::linear_combination`）。
    ///
    /// 解析に先立って準備計算（`ensure_preparation`）を実行し、スラブ荷重・躯体
    /// 自重を「DL」等の標準ケースへ、階が定義済みなら地震荷重を「EX」「EY」
    /// ケースへ同期する。
    /// 組合せが空の地震荷重ケースを参照している場合は解かずにエラーで案内する
    /// （地震項が黙って 0 になるのを防ぐ）。
    pub fn run_combination(&mut self, index: usize) {
        let ready = self.begin_analysis();
        if !ready {
            self.invalidate_static_combo(index);
            return;
        }
        if let Some(job) = self.combination_job(index) {
            self.apply_combo_result(job.id(), job.run());
        }
    }

    fn combination_job(&mut self, index: usize) -> Option<CombinationJob> {
        match CombinationJob::new(&self.core.model, index) {
            Ok(job) => Some(job),
            Err(error) => {
                self.invalidate_static_combo(index);
                if let Some(combo) = self.core.model.combinations.get(index) {
                    self.calculation_error(DiagnosticScope::Combo(combo.id), error);
                } else {
                    self.report_error(error);
                }
                None
            }
        }
    }

    /// 個別解析の成否を組合せIDで反映する。
    pub(in crate::app) fn apply_combo_result(
        &mut self,
        id: sepika_core::ids::LoadCombinationId,
        res: Result<StaticAllComputed, String>,
    ) {
        match res {
            Ok(items) => self.store_static_results(items, false, true),
            Err(e) => {
                self.remove_excluded_static_results(&(Vec::new(), vec![id]));
                self.calculation_error(DiagnosticScope::Combo(id), e);
            }
        }
    }

    /// 荷重組合せ解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_combination_job(&mut self, index: usize) {
        let ready = self.begin_analysis_job();
        if !ready {
            if self.core.scoped.job.is_none() {
                self.invalidate_static_combo(index);
            }
            return;
        }
        let Some(job) = self.combination_job(index) else {
            return;
        };
        self.spawn_analysis_job(AnalysisJobKind::Combination, move || JobResult::Combo {
            id: job.id(),
            res: Self::run_compute(|| job.run()),
        });
    }

    /// 一括解析（全荷重ケース単体＋全荷重組合せ）を実行し、結果を `bundle` へ
    /// 格納する（解析パネル「▶▶ 一括解析」の入口）。
    ///
    /// 個別の解析エラーは処理を止めず、件数と最初のエラー内容を `last_error` に
    /// まとめる。失敗・除外対象の旧結果を削除し、対象外の結果は保持する。
    pub fn run_static_all(&mut self) {
        if !self.begin_analysis() {
            self.invalidate_static_all_targets();
            return;
        }
        if self.core.model.load_cases.is_empty() {
            self.invalidate_static_all_targets();
            self.calculation_error(
                DiagnosticScope::StaticBatch,
                "荷重ケースがありません。解析する荷重ケースを作成してください。",
            );
            return;
        }
        let computed = compute_static_all(self.core.model.clone());
        self.apply_static_all_result(computed);
    }

    pub(super) fn invalidate_missing_lateral_results(&mut self, ids: &[LoadCaseId]) {
        let affected: Vec<_> = self
            .core
            .model
            .load_cases
            .iter()
            .filter(|case| ids.contains(&case.id) && is_empty_lateral_case(case))
            .map(|case| case.id)
            .collect();
        if affected.is_empty() {
            return;
        }
        self.invalidate_static_cases(&affected);
    }

    pub(super) fn invalidate_static_cases(&mut self, affected: &[LoadCaseId]) {
        self.invalidate_static_cases_with_keys(affected, []);
    }

    pub(super) fn invalidate_static_cases_with_keys(
        &mut self,
        affected: &[LoadCaseId],
        extra_keys: impl IntoIterator<Item = StaticCaseKey>,
    ) {
        let keys = affected
            .iter()
            .copied()
            .map(StaticCaseKey::User)
            .chain(
                affected
                    .iter()
                    .filter_map(|id| self.standard_lateral_case(*id)),
            )
            .chain(extra_keys)
            .collect();
        let combos = self
            .core
            .model
            .combinations
            .iter()
            .filter(|combo| combo.terms.iter().any(|(id, _)| affected.contains(id)))
            .map(|combo| combo.id)
            .collect();
        self.remove_excluded_static_results(&(keys, combos));
    }

    pub(in crate::app) fn invalidate_static_key(&mut self, key: StaticCaseKey) {
        let id = match key {
            StaticCaseKey::User(id) => Some(id),
            StaticCaseKey::Seismic(dir) => self.seismic_case_id(dir),
        };
        if let Some(id) = id {
            self.invalidate_static_cases(&[id]);
        } else {
            self.remove_excluded_static_results(&(vec![key], Vec::new()));
        }
    }

    pub(super) fn invalidate_static_combo(&mut self, index: usize) {
        if let Some(combo) = self.core.model.combinations.get(index) {
            self.remove_excluded_static_results(&(Vec::new(), vec![combo.id]));
        }
    }

    pub(super) fn invalidate_static_all_targets(&mut self) {
        let ids: Vec<_> = self
            .core
            .model
            .load_cases
            .iter()
            .map(|case| case.id)
            .collect();
        self.invalidate_static_cases(&ids);
        let ids = self
            .core
            .model
            .combinations
            .iter()
            .map(|combo| combo.id)
            .collect();
        self.remove_excluded_static_results(&(Vec::new(), ids));
    }

    /// 失敗・除外対象の旧結果を削除し、最後に成功した組合せまたはケースを表示する。
    pub(in crate::app) fn apply_static_all_result(
        &mut self,
        computed: Result<StaticAllComputed, String>,
    ) {
        self.reject_result_contracts();
        let items = match computed {
            Ok(items) => items,
            Err(e) => {
                self.invalidate_static_all_targets();
                self.calculation_error(DiagnosticScope::StaticBatch, e);
                return;
            }
        };

        self.clear_attempt(&DiagnosticScope::StaticBatch);
        self.store_static_results(items, true, true);
    }

    pub(in crate::app) fn store_static_results(
        &mut self,
        items: StaticAllComputed,
        select_case: bool,
        run_design: bool,
    ) {
        let mut errors = Vec::new();
        let mut failed_cases = Vec::new();
        let mut failed_combos = Vec::new();
        let mut failure_reasons = std::collections::HashMap::new();
        for failure in items.failures {
            match failure {
                StaticFailure::Case(id, reason) => {
                    self.record_attempt(
                        DiagnosticScope::Static(self.static_case_key(id)),
                        Diagnostic::new("D09004", DiagSeverity::Error, &reason),
                    );
                    failed_cases.push(id);
                    errors.push(reason);
                }
                StaticFailure::Combination(id, reason) => {
                    self.record_attempt(
                        DiagnosticScope::Combo(id),
                        Diagnostic::new("D09005", DiagSeverity::Error, &reason),
                    );
                    failure_reasons.insert(id, reason.clone());
                    failed_combos.push(id);
                    errors.push(reason);
                }
            }
        }
        self.invalidate_static_cases(&failed_cases);
        self.remove_excluded_static_results(&(Vec::new(), failed_combos));
        // 精算周期を使う入力の記録には、取り出す前の固有値解析結果が必要。
        let mut inputs = std::collections::HashMap::new();
        let cases: Vec<_> = items
            .cases
            .into_iter()
            .map(|(id, res)| {
                let key = self.static_case_key(id);
                (
                    key,
                    self.static_input(ResultInputKey::Static(key), &mut inputs),
                    res,
                )
            })
            .collect();
        let combos: Vec<_> = items
            .combos
            .into_iter()
            .map(|(id, res)| {
                let input = self.static_input(ResultInputKey::Combo(id), &mut inputs);
                (
                    input,
                    StoredCombination::new(id, self.static_terms(&res).collect()),
                )
            })
            .collect();
        let had_results = self.core.scoped.results.is_some();
        let mut bundle = if cases.is_empty() && combos.is_empty() {
            self.core.scoped.results.take().unwrap_or_default()
        } else {
            self.take_results_for_analysis()
        };
        let reference = self.result_source_reference();
        let seismic_changed = cases
            .iter()
            .any(|(k, _, _)| matches!(k, StaticCaseKey::Seismic(_)));
        let last_case = cases.last().map(|(key, _, _)| *key);
        if !cases.is_empty() {
            for (key, input, response) in &cases {
                self.clear_attempt(&DiagnosticScope::Static(*key));
                bundle.record_scoped_input(
                    ResultInputKey::Static(*key),
                    input.clone(),
                    reference.clone(),
                );
                bundle.record_static_case(&self.core.model, *key, response);
            }
            let statics = bundle.statics_mut();
            statics.retain(|(key, _)| !cases.iter().any(|(k, _, _)| k == key));
            statics.extend(cases.into_iter().map(|(key, _, res)| (key, res)));
        }
        let mut last_combo = None;
        for (input, res) in combos {
            self.clear_attempt(&DiagnosticScope::Combo(res.id));
            let Some(pos) =
                store_combination(&mut bundle, &self.core.model, res, input, reference.clone())
            else {
                continue;
            };
            last_combo = Some(pos);
        }

        bundle.prepare_combination_responses();
        let display = match last_combo {
            Some(pos) => Some(StaticKey::Combo(pos)),
            None if select_case => last_case.map(StaticKey::Case),
            None => {
                if had_results || last_case.is_some() {
                    self.core.scoped.results = Some(bundle);
                }
                self.report_error(errors.join(" / "));
                return;
            }
        };
        let Some(display) = display else {
            if had_results {
                self.core.scoped.results = Some(bundle);
            }
            self.report_error(format!(
                "一括解析エラー（{} 件すべて失敗）: {}",
                errors.len(),
                errors.first().cloned().unwrap_or_default()
            ));
            return;
        };
        if let StaticKey::Combo(index) = display {
            if let Err(reason) = bundle.display_combination(index) {
                errors.push(reason);
            }
        }
        self.core.scoped.results = Some(bundle);
        if seismic_changed {
            self.record_story_metrics();
        }
        self.core.scoped.last_static = Some(display);
        self.notify(Change::StaticSelected(display));
        self.core.scoped.staleness.mark_fresh();
        if !run_design {
            return;
        }
        if select_case {
            self.run_all_design_checks();
            let mut changed = false;
            if let Some(bundle) = self.core.scoped.results.as_mut() {
                for row in &mut bundle.design_rows {
                    let sepika_design_jp::design_load::DesignLoad::Combination(id) = row.source
                    else {
                        continue;
                    };
                    if let (CheckStatus::Failed(reason), Some(error)) =
                        (&mut row.status, failure_reasons.remove(&id))
                    {
                        *reason = error;
                        changed = true;
                    }
                }
            }
            if changed {
                self.record_design_assessments();
            }
        } else {
            self.run_design_check_using_single();
        }

        if !errors.is_empty() {
            self.report_error(format!("{} 件でエラー: {}", errors.len(), errors[0]));
        }
    }

    pub(in crate::app) fn remove_excluded_static_results(
        &mut self,
        excluded: &(Vec<StaticCaseKey>, Vec<sepika_core::ids::LoadCombinationId>),
    ) {
        if excluded.0.is_empty() && excluded.1.is_empty() {
            return;
        }
        let Some(bundle) = self.core.scoped.results.as_mut() else {
            return;
        };
        let mut kept = 0;
        let remap = StaticRemap {
            cases: excluded.0.clone(),
            combos: bundle
                .combos
                .iter()
                .map(|(_, c)| {
                    (!excluded.1.contains(&c.id)).then(|| {
                        kept += 1;
                        kept - 1
                    })
                })
                .collect(),
        };
        let invalid_display = self.core.scoped.last_static.is_some()
            && remap.resolve(self.core.scoped.last_static).is_none();
        self.core.scoped.last_static = remap.resolve(self.core.scoped.last_static);
        let excluded_input = |key: &ResultInputKey| match key {
            ResultInputKey::Static(key) => excluded.0.contains(key),
            ResultInputKey::Combo(id) => excluded.1.contains(id),
            _ => false,
        };
        let invalid_design = bundle
            .design_rows
            .iter()
            .any(|row| row.checks().is_some() && excluded_input(&row.source.into()));

        bundle
            .statics_mut()
            .retain(|(key, _)| !excluded.0.contains(key));
        bundle.combos.retain(|(_, c)| !excluded.1.contains(&c.id));
        bundle.remove_inputs(excluded_input);
        bundle.prepare_combination_responses();
        if invalid_design || invalid_display && bundle.design_rows.is_empty() {
            bundle.clear_design_results();
        }
        if !bundle.has_analysis_results() {
            bundle.analysis_contract_version = None;
        }
        self.notify(Change::StaticRemoved(remap));
    }

    /// 一括解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_static_all_job(&mut self) {
        if !self.begin_analysis_job() {
            if self.core.scoped.job.is_none() {
                self.invalidate_static_all_targets();
            }
            return;
        }
        if self.core.model.load_cases.is_empty() {
            self.invalidate_static_all_targets();
            self.calculation_error(
                DiagnosticScope::StaticBatch,
                "荷重ケースがありません。解析する荷重ケースを作成してください。",
            );
            return;
        }
        let model = self.core.model.clone();
        self.spawn_analysis_job(AnalysisJobKind::StaticAll, move || {
            JobResult::StaticAll(Self::run_compute(|| compute_static_all(model)))
        });
    }

    pub fn current_static(&self) -> Option<&sepika_solver::statics::linear::StaticOnce> {
        self.static_result(self.core.scoped.last_static?)
    }

    /// 指定結果を取得する。現入力との一致は require_result_input で確認する。
    pub fn static_result(
        &self,
        key: StaticKey,
    ) -> Option<&sepika_solver::statics::linear::StaticOnce> {
        let bundle = self.core.scoped.results.as_ref()?;
        match key {
            StaticKey::Case(case_key) => bundle
                .statics
                .iter()
                .find(|(k, _)| *k == case_key)
                .map(|(_, s)| s),
            StaticKey::Combo(idx) => bundle.combo_response(idx),
        }
    }

    /// 結果表示の対象を切り替える（ナビゲータ・結果タブの選択ドロップダウン共通）。
    ///
    /// 応力図を切り替え、対応する検定詳細が保存されていれば参照する。
    /// 該当キーの解析結果がない場合は対象を変えずに false を返す。
    pub fn select_displayed_result(&mut self, key: StaticKey) -> bool {
        if let (StaticKey::Combo(index), Some(bundle)) = (key, &self.core.scoped.results) {
            if let Err(reason) = bundle.display_combination(index) {
                self.report_error(reason);
                return false;
            }
        } else if self.static_result(key).is_none() {
            return false;
        }
        self.core.scoped.last_static = Some(key);
        self.notify(Change::StaticSelected(key));
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            if let (true, StaticKey::Combo(i)) = (bundle.check_all_combinations, key) {
                let id = bundle.combos[i].1.id;
                if let Some(index) = bundle.design_rows.iter().position(|r| {
                    r.source == sepika_design_jp::design_load::DesignLoad::Combination(id)
                }) {
                    self.select_check_detail(index);
                }
            }
        }
        true
    }

    /// 同期済みの EX/EY ケースを線形静的解析し、結果を格納する。
    /// 結果は `StaticCaseKey::Seismic(dir)` に格納するため、X/Y 双方の地震静的結果
    /// および任意のユーザー荷重ケースの結果と衝突せず共存できる。
    /// 準備計算 `ensure_preparation` が Ai 荷重を同期する。
    pub fn run_seismic(&mut self, dir: SeismicDir) {
        let ready = self.begin_analysis();
        if let Some(id) = self.seismic_case_id(dir) {
            self.invalidate_missing_lateral_results(&[id]);
        }
        if !ready {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            return;
        }
        let Some(lc) = self.seismic_case_id(dir) else {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.calculation_error(
                DiagnosticScope::Static(StaticCaseKey::Seismic(dir)),
                "地震荷重ケースがありません",
            );
            return;
        };
        if let Err(msg) = self.check_seismic_period_for_synced_case(lc) {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.calculation_error(DiagnosticScope::Static(StaticCaseKey::Seismic(dir)), msg);
            return;
        }
        let res = sepika_job::compute::compute_linear_static(self.core.model.clone(), lc)
            .map_err(|e| e.to_string());
        self.apply_static_case_result(StaticCaseKey::Seismic(dir), res);
    }

    /// 地震静的解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_seismic_job(&mut self, dir: SeismicDir) {
        let ready = self.begin_analysis_job();
        if self.core.scoped.job.is_none() {
            if let Some(id) = self.seismic_case_id(dir) {
                self.invalidate_missing_lateral_results(&[id]);
            }
        }
        if !ready {
            if self.core.scoped.job.is_none() {
                self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            }
            return;
        }
        let Some(lc) = self.seismic_case_id(dir) else {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.calculation_error(
                DiagnosticScope::Static(StaticCaseKey::Seismic(dir)),
                "地震荷重ケースがありません",
            );
            return;
        };
        if let Err(msg) = self.check_seismic_period_for_synced_case(lc) {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.calculation_error(DiagnosticScope::Static(StaticCaseKey::Seismic(dir)), msg);
            return;
        }
        let model = self.core.model.clone();
        self.spawn_analysis_job(AnalysisJobKind::Seismic, move || JobResult::StaticCase {
            key: StaticCaseKey::Seismic(dir),
            res: Box::new(Self::run_compute(|| {
                sepika_job::compute::compute_linear_static(model, lc).map_err(|e| e.to_string())
            })),
        });
    }

    pub fn seismic_case_id(&self, dir: SeismicDir) -> Option<LoadCaseId> {
        self.core
            .model
            .load_cases
            .iter()
            .find(|case| SeismicDir::from_standard_case(case) == Some(dir))
            .map(|case| case.id)
    }

    pub(crate) fn check_seismic_period_for_synced_case(
        &self,
        id: LoadCaseId,
    ) -> Result<(), String> {
        if self.core.analysis_cfg.ai_mode == AiMode::SemiPrecise
            && self
                .core
                .model
                .load_case(id)
                .is_some_and(|case| case.nodal.iter().any(|load| load.source.is_seismic_auto()))
        {
            self.design_seismic_period()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {

    use super::*;

    #[test]
    fn edited_combination_requires_each_case_even_when_its_factors_cancel() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        let first = LoadCaseId(0);
        let second = LoadCaseId(1);
        app.core.model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Other;
        let id = sepika_core::ids::LoadCombinationId(0);
        app.core.model.combinations = vec![sepika_core::model::LoadCombination {
            id,
            display_only: false,
            name: "荷重項の追加".into(),
            terms: vec![(first, 1.0)],
        }];
        app.run_combination(0);
        assert_eq!(app.core.scoped.results.as_ref().unwrap().statics.len(), 1);
        app.core.model.combinations[0]
            .terms
            .extend([(second, 1.0), (second, -1.0)]);
        assert!(app.refresh_edited_combinations());
        assert!(app.core.scoped.results.as_ref().unwrap().combos.is_empty());
        app.run_static_all();
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert_eq!(
            bundle.recorded_combination(id).unwrap().1.terms,
            [
                (StaticCaseKey::User(first), 1.0),
                (StaticCaseKey::User(second), 0.0),
            ]
        );
    }

    #[test]
    fn empty_combination_has_zero_displacement_without_a_case_response() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.core.model.combinations = vec![sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "空".into(),
            terms: Vec::new(),
        }];
        app.run_combination(0);
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(bundle.statics.is_empty());
        assert_eq!(
            bundle.combo_response(0).unwrap().disp,
            vec![[0.0; 6]; app.core.model.nodes.len()]
        );
    }

    #[test]
    fn connected_beam_keeps_distinct_real_end_and_face_forces_after_reopening() {
        use crate::app::steel_beam_span_tests::input;
        use sepika_core::model::{MemberLoad, MemberLoadKind};
        use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};
        use sepika_solver::statics::linear::{linear_static_once, StaticOnce};

        let mut model = input::split_cantilever(input::cantilever(0.0, 0.0, None), input::SPLIT_MM);
        model.steel_design_attrs.clear();
        let length_mm = input::LENGTH_MM - input::SPLIT_MM;
        let face_mm = 1.6e-6;
        let xi = 1.0 - face_mm / length_mm;
        model.elements[1].rigid_zone.face_j = Some(face_mm);
        model.load_cases[0].member.push(MemberLoad::manual(
            input::SECOND_BEAM,
            [0.0, 0.0, 1.0],
            MemberLoadKind::Point {
                a: length_mm - face_mm / 2.0,
                p: 3000.0,
            },
        ));
        let response = linear_static_once(&model, input::DEAD).unwrap();
        let cuts = |response: &StaticOnce| {
            let forces = &response
                .member_forces
                .iter()
                .find(|(id, _)| *id == input::SECOND_BEAM)
                .unwrap()
                .1;
            [xi, 1.0].map(|target| forces.at.iter().find(|(pos, _)| *pos == target).unwrap().1)
        };
        let original = cuts(&response);
        assert!((original[0][1].abs() - 3000.0).abs() < 1e-4, "{original:?}");
        assert!(original[1][1].abs() < 1e-4, "{original:?}");
        let path = std::env::temp_dir().join(format!("sepika-face-{}.ovika", std::process::id()));
        let results = rmp_serde::to_vec_named(&response).unwrap();
        save_ovika(
            &path,
            &model,
            OvikaExtras {
                results: Some(&results),
                ..Default::default()
            },
        )
        .unwrap();
        let loaded = load_ovika(&path).unwrap();
        let loaded_response: StaticOnce = rmp_serde::from_slice(&loaded.results.unwrap()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(cuts(&loaded_response), original);
    }

    include!("../../../tests/support/linear_static_fixtures.rs");

    #[test]
    fn saved_combination_requires_displacements_for_all_model_nodes() {
        let mut app = lifecycle_app();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let key = ResultInputKey::Combo(bundle.combos[0].1.id);
        for (_, response) in bundle.statics_mut() {
            response.disp.pop();
        }
        let reason = app.require_result_input(key).unwrap_err();
        assert!(
            reason.contains("節点変位の数がモデルと一致しません"),
            "{reason}"
        );
    }

    #[test]
    fn unselected_check_borrows_only_an_existing_combined_response() {
        use std::borrow::Cow;

        let mut app = lifecycle_app();
        app.select_displayed_result(StaticKey::Combo(1));
        let bundle = app.core.scoped.results.as_ref().unwrap();
        let combo = &bundle.combos[0].1;
        let key = ResultInputKey::Combo(combo.id);
        let terms = [(LoadCaseId(0), 1.0)];
        let frame = app
            .verified_design_frame(&key, &mut Default::default(), &terms)
            .unwrap();
        assert!(matches!(frame.selected, Cow::Owned(_)));
        assert_eq!(frame.selected.disp, frame.cases[0].1.disp);
        assert!(combo.cached_response().is_none());

        let displayed = bundle.combo_response(0).unwrap();
        let frame = app
            .verified_design_frame(&key, &mut Default::default(), &terms)
            .unwrap();
        assert!(matches!(frame.selected, Cow::Borrowed(r) if std::ptr::eq(r, displayed)));
        assert!(app
            .verified_design_frame(&key, &mut Default::default(), &[(LoadCaseId(0), -1.0)])
            .is_err());
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle.statics_mut()[0].1.disp[0][0] = 42.0;
        assert!(bundle.combos[0].1.cached_response().is_none());
        let frame = app
            .verified_design_frame(&key, &mut Default::default(), &terms)
            .unwrap();
        assert_eq!(frame.selected.disp[0][0], 42.0);
    }

    #[test]
    fn case_failure_removes_unexecuted_dependencies_and_selected_cache() {
        let mut app = lifecycle_app();
        app.select_displayed_result(StaticKey::Combo(0));
        app.apply_static_case_result(StaticCaseKey::User(LoadCaseId(0)), Err("求解失敗".into()));
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(!bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
        assert!(bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(1))));
        assert_eq!(
            bundle
                .combos
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>(),
            ["保持", "対象外"]
        );
        assert!(app.current_static().is_none());
        assert!(bundle.member_checks.is_empty());
    }

    #[test]
    fn batch_partial_success_and_all_failure_remove_only_failed_targets() {
        for partial in [false, true] {
            let mut app = lifecycle_app();
            app.select_displayed_result(StaticKey::Combo(0));
            let success = app.core.scoped.results.as_ref().unwrap().statics[1]
                .1
                .clone();
            let mut batch = StaticAllComputed::default();
            batch
                .failures
                .push(StaticFailure::Case(LoadCaseId(0), "単体失敗".into()));
            batch.failures.push(StaticFailure::Combination(
                sepika_core::ids::LoadCombinationId(0),
                "依存ケース失敗".into(),
            ));
            if partial {
                batch.cases.push((LoadCaseId(1), success.clone()));
                batch.combos.push((
                    sepika_core::ids::LoadCombinationId(1),
                    vec![(LoadCaseId(1), 1.0)],
                ));
            } else {
                batch
                    .failures
                    .push(StaticFailure::Case(LoadCaseId(1), "単体失敗".into()));
                batch.failures.push(StaticFailure::Combination(
                    sepika_core::ids::LoadCombinationId(1),
                    "依存ケース失敗".into(),
                ));
            }
            app.apply_static_all_result(Ok(batch));
            let bundle = app.core.scoped.results.as_ref().unwrap();
            assert!(!bundle
                .statics
                .iter()
                .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
            assert_eq!(
                bundle
                    .statics
                    .iter()
                    .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(1))),
                partial
            );
            assert!(bundle
                .statics
                .iter()
                .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(99))));
            assert!(bundle.combos.iter().any(|(name, _)| name == "対象外"));
            assert!(!bundle.combos.iter().any(|(name, _)| name == "依存"));
            assert_eq!(app.current_static().is_some(), partial);
        }
    }

    #[test]
    fn batch_exclusion_removes_non_seismic_case_and_dependencies() {
        let mut app = lifecycle_app();
        app.select_displayed_result(StaticKey::Combo(1));
        app.core.model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Wind;
        app.core.model.load_cases[1].nodal.clear();
        app.run_static_all();
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(app.core.scoped.last_error.is_some());
        assert!(!bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(1))));
        assert!(!bundle.combos.iter().any(|(name, _)| name == "保持"));
        assert!(bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
        assert!(bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(99))));
        assert!(bundle.combos.iter().any(|(name, _)| name == "対象外"));
        assert_eq!(app.core.scoped.last_static, Some(StaticKey::Combo(0)));
        assert_eq!(
            app.current_static().unwrap().disp,
            bundle.combo_response(0).unwrap().disp
        );
    }

    #[test]
    fn batch_solver_preparation_failure_removes_execution_targets_only() {
        let mut app = lifecycle_app();
        app.select_displayed_result(StaticKey::Combo(0));
        app.apply_static_all_result(Err("解析準備失敗".into()));
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert_eq!(bundle.statics.len(), 1);
        assert_eq!(bundle.statics[0].0, StaticCaseKey::User(LoadCaseId(99)));
        assert_eq!(bundle.combos.len(), 1);
        assert_eq!(bundle.combos[0].0, "対象外");
        assert!(app.current_static().is_none());
    }
}

#[cfg(test)]
mod static_analysis_settings_tests {
    use super::*;
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-solver/tests/support/static_analysis_model.rs"
    ));

    fn settings_app(kind: sepika_core::model::ElementKind) -> App {
        let mut model = scalar_model(kind);
        model.stress_cfg.no_long_axial_column = true;
        model.stress_cfg.no_long_axial_brace = true;
        let mut app = App::default();
        app.load_model(model);
        app
    }

    fn assert_response(app: &App, factor: f64) {
        let result = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .statics
            .iter()
            .find(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0)))
            .unwrap()
            .1;
        let expected_u = -1000.0 / (200000.0 + factor * 200000.0);
        let expected_n = factor * 200000.0 * expected_u;
        assert!((result.disp[1][2] / expected_u - 1.0).abs() < 1e-10);
        assert!((result.member_forces[0].1.at[0].1[0] / expected_n - 1.0).abs() < 1e-10);
    }

    #[test]
    fn gui_sync_background_single_and_batch_adopt_static_settings() {
        use sepika_core::model::ElementKind;
        for kind in [ElementKind::Beam, ElementKind::Brace] {
            let factor = 1e-6;
            for mode in 0..4 {
                let mut app = settings_app(kind);
                match mode {
                    0 => app.run_linear_static(LoadCaseId(0)),
                    1 => {
                        app.start_linear_static_job(LoadCaseId(0));
                        crate::app::tests::wait_for_job(&mut app);
                    }
                    2 => app.run_static_all(),
                    _ => {
                        app.start_static_all_job();
                        crate::app::tests::wait_for_job(&mut app);
                    }
                }
                assert!(
                    app.core.scoped.last_error.is_none(),
                    "{:?}",
                    app.core.scoped.last_error
                );
                assert_response(&app, factor);
            }
        }
    }
}
