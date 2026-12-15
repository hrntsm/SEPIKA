//! 線形静的解析（荷重ケース・組合せ・一括・地震静的）と結果の表示切替。

use super::*;
use sepika_job::static_analysis::{
    compute_static_all, standard_seismic_direction, CombinationJob, StaticFailure,
};

impl App {
    pub fn rerun_after_steel_route_two_setting_changed(&mut self) {
        let combo_index = self.selected_design_source().and_then(|key| {
            let ResultInputKey::Combo(name) = key else {
                return None;
            };
            self.core.model.combinations.iter().position(|combo| {
                combo.name == name
                    && sepika_job::steel_route_two::is_standard_route_two_combination(
                        &self.core.model,
                        combo,
                    )
            })
        });
        if let Some(index) = combo_index {
            self.start_combination_job(index);
        } else {
            self.run_design_check();
        }
    }

    /// 線形静的解析を実行し、結果を `self.core.scoped.results` に格納する。
    /// 指定した荷重ケースが存在しない場合はエラーメッセージをセット。
    ///
    /// 解析に先立って準備計算（`ensure_preparation`）を実行する。剛域を反映し、
    /// スラブ荷重・躯体自重を「DL」等の標準ケースへ、階が定義済みなら
    /// 地震荷重を「EX」「EY」ケースへ同期する（モデル・関連設定が前回同期時から
    /// 変わっていなければ荷重の再計算は丸ごとスキップする）。
    pub fn run_linear_static(&mut self, lc: LoadCaseId) {
        if self.studies.running.is_some() {
            self.report_error("解析実行中です");
            return;
        }
        let ready = self.begin_analysis();
        self.invalidate_missing_lateral_results(&[lc]);
        if !ready {
            self.invalidate_static_cases(&[lc]);
            return;
        }
        let key = self
            .standard_lateral_case(lc)
            .unwrap_or(StaticCaseKey::User(lc));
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
                let member_forces = res.member_forces.clone();
                let panel_moments = res.panel_moments.clone();
                let mut bundle = self.take_results_for_analysis();
                bundle.record_scoped_input(input_key, input, self.result_source_reference());
                bundle.statics.retain(|(id, _)| *id != key);
                bundle.statics.push((key, res));
                bundle.member_forces = member_forces;
                bundle.panel_moments = panel_moments;
                self.core.scoped.results = Some(bundle);
                self.core.scoped.last_static = Some(StaticKey::Case(key));
                self.ui.scoped.nav.focus_result = Some(StaticKey::Case(key));
                self.core.scoped.staleness.mark_fresh();
                self.run_design_check();
            }
            Err(e) => {
                self.invalidate_static_key(key);
                self.report_error(e);
            }
        }
    }

    /// 準備計算が自動生成する標準ケース（EX/EY）のうち、どれに当たるかを
    /// 荷重ケース名と種別から判別する。専用の結果キー
    /// （[`StaticCaseKey::Seismic`]）を持つケースであり、
    /// 剛心の精算・保有水平耐力の判定などがその結果を参照する。
    pub(crate) fn standard_lateral_case(&self, lc: LoadCaseId) -> Option<StaticCaseKey> {
        standard_seismic_direction(self.core.model.load_case(lc)?).map(StaticCaseKey::Seismic)
    }

    /// 荷重ケース 1 つの静的解析をバックグラウンドで実行する（解析パネルの
    /// 「荷重ケース」実行ボタンの入口）。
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
        if self.core.scoped.job.is_none() && self.studies.running.is_none() {
            self.invalidate_missing_lateral_results(&[lc]);
        }
        if !ready {
            if self.core.scoped.job.is_none() && self.studies.running.is_none() {
                self.invalidate_static_cases(&[lc]);
            }
            return;
        }
        let model = self.core.model.clone();
        let key = self
            .standard_lateral_case(lc)
            .unwrap_or(StaticCaseKey::User(lc));
        self.spawn_analysis_job("線形静的解析", move || JobResult::StaticCase {
            key,
            res: Self::run_compute(|| {
                sepika_job::compute::compute_linear_static(model, lc).map_err(|e| e.to_string())
            }),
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

    /// 荷重組合せ解析を実行し、結果を `bundle.combos` に格納する。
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
        if self.studies.running.is_some() {
            self.report_error("解析実行中です");
            return;
        }
        let ready = self.begin_analysis();
        if !ready {
            self.invalidate_static_combo(index);
            return;
        }
        if let Some(job) = self.combination_job(index) {
            self.apply_combo_result(job.name().to_owned(), job.run());
        }
    }

    fn combination_job(&mut self, index: usize) -> Option<CombinationJob> {
        match CombinationJob::new(
            &self.core.model,
            index,
            self.core.analysis_cfg.steel_route_two,
        ) {
            Ok(job) => Some(job),
            Err(error) => {
                self.invalidate_static_combo(index);
                self.report_error(error);
                None
            }
        }
    }

    /// 組合せ解析の結果を適用する（bundle.combos への格納・
    /// last_static 設定・design_term 自動判定・design_check の実行）。
    /// `name` は組合せ名（`bundle.combos` 内の名前一致検索・再実行時の位置差替に
    /// 使う。`run_combination`/`start_combination_job` 双方から使う）。
    pub(super) fn apply_combo_result(
        &mut self,
        name: String,
        res: Result<sepika_solver::statics::linear::StaticOnce, String>,
    ) {
        let input_key = ResultInputKey::Combo(name.clone());
        let input = self.result_input(&input_key);
        match res {
            Ok(res) => {
                let member_forces = res.member_forces.clone();
                let panel_moments = res.panel_moments.clone();
                let mut bundle = self.take_results_for_analysis();
                bundle.record_scoped_input(input_key, input, self.result_source_reference());
                let pos = match bundle.combos.iter().position(|(n, _)| *n == name) {
                    Some(pos) => {
                        bundle.combos[pos].1 = res;
                        pos
                    }
                    None => {
                        bundle.combos.push((name.clone(), res));
                        bundle.combos.len() - 1
                    }
                };
                bundle.member_forces = member_forces;
                bundle.panel_moments = panel_moments;
                self.core.scoped.results = Some(bundle);
                self.core.scoped.last_static = Some(StaticKey::Combo(pos));
                self.ui.scoped.nav.focus_result = Some(StaticKey::Combo(pos));
                self.core.scoped.staleness.mark_fresh();
                self.run_design_check();
            }
            Err(e) => {
                self.remove_excluded_static_results(&(Vec::new(), vec![name]));
                self.report_error(e);
            }
        }
    }

    /// 荷重組合せ解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_combination_job(&mut self, index: usize) {
        let ready = self.begin_analysis_job();
        if !ready {
            if self.core.scoped.job.is_none() && self.studies.running.is_none() {
                self.invalidate_static_combo(index);
            }
            return;
        }
        let Some(job) = self.combination_job(index) else {
            return;
        };
        self.spawn_analysis_job("荷重組合せ解析", move || JobResult::Combo {
            name: job.name().to_owned(),
            res: Self::run_compute(|| job.run()),
        });
    }

    /// 一括解析（全荷重ケース単体＋全荷重組合せ）を実行し、結果を `bundle` へ
    /// 格納する（解析パネル「▶▶ 一括解析」の入口）。
    ///
    /// 個別の解析エラーは処理を止めず、件数と最初のエラー内容を `last_error` に
    /// まとめる。失敗・除外対象の旧結果を削除し、対象外の結果は保持する。
    pub fn run_static_all(&mut self) {
        if self.studies.running.is_some() {
            self.report_error("解析実行中です");
            return;
        }
        if !self.begin_analysis() {
            self.invalidate_static_all_targets();
            return;
        }
        if self.core.model.load_cases.is_empty() {
            self.invalidate_static_all_targets();
            self.report_error("荷重ケースがありません。荷重タブで作成してください。");
            return;
        }
        let computed = compute_static_all(
            self.core.model.clone(),
            self.core.analysis_cfg.steel_route_two,
        );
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
            .map(|combo| combo.name.clone())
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
            self.remove_excluded_static_results(&(Vec::new(), vec![combo.name.clone()]));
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
        let names = self
            .core
            .model
            .combinations
            .iter()
            .map(|combo| combo.name.clone())
            .collect();
        self.remove_excluded_static_results(&(Vec::new(), names));
    }

    /// 失敗・除外対象の旧結果を削除し、最後に成功した組合せまたはケースを表示する。
    pub(super) fn apply_static_all_result(&mut self, computed: Result<StaticAllComputed, String>) {
        self.reject_result_contracts();
        let items = match computed {
            Ok(items) => items,
            Err(e) => {
                self.invalidate_static_all_targets();
                self.report_error(e);
                return;
            }
        };

        let mut errors = Vec::new();
        let mut failed_cases = Vec::new();
        let mut failed_combos = Vec::new();
        for failure in items.failures {
            match failure {
                StaticFailure::Case(id, reason) => {
                    failed_cases.push(id);
                    errors.push(reason);
                }
                StaticFailure::Combination(name, reason) => {
                    failed_combos.push(name);
                    errors.push(reason);
                }
            }
        }
        self.invalidate_static_cases(&failed_cases);
        self.remove_excluded_static_results(&(Vec::new(), failed_combos));
        // 精算周期を使う入力の記録には、取り出す前の固有値解析結果が必要。
        let cases: Vec<_> = items
            .cases
            .into_iter()
            .map(|(id, res)| {
                let key = self
                    .standard_lateral_case(id)
                    .unwrap_or(StaticCaseKey::User(id));
                (key, self.result_input(&ResultInputKey::Static(key)), res)
            })
            .collect();
        let combos: Vec<_> = items
            .combos
            .into_iter()
            .map(|(name, res)| {
                let input = self.result_input(&ResultInputKey::Combo(name.clone()));
                (name, input, res)
            })
            .collect();
        let had_results = self.core.scoped.results.is_some();
        let mut bundle = if cases.is_empty() && combos.is_empty() {
            self.core.scoped.results.take().unwrap_or_default()
        } else {
            self.take_results_for_analysis()
        };
        let mut last_case = None;
        for (key, input, res) in cases {
            bundle.record_scoped_input(
                ResultInputKey::Static(key),
                input,
                self.result_source_reference(),
            );
            bundle.statics.retain(|(k, _)| *k != key);
            bundle.statics.push((key, res));
            last_case = Some(key);
        }
        let mut last_combo = None;
        for (name, input, res) in combos {
            bundle.record_scoped_input(
                ResultInputKey::Combo(name.clone()),
                input,
                self.result_source_reference(),
            );
            let pos = match bundle.combos.iter().position(|(n, _)| *n == name) {
                Some(pos) => {
                    bundle.combos[pos].1 = res;
                    pos
                }
                None => {
                    bundle.combos.push((name, res));
                    bundle.combos.len() - 1
                }
            };
            last_combo = Some(pos);
        }

        let display = match last_combo {
            Some(pos) => Some(StaticKey::Combo(pos)),
            None => last_case.map(StaticKey::Case),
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
        let displayed = match display {
            StaticKey::Combo(pos) => bundle
                .combos
                .get(pos)
                .map(|(_, s)| (s.member_forces.clone(), s.panel_moments.clone())),
            StaticKey::Case(key) => bundle
                .statics
                .iter()
                .find(|(k, _)| *k == key)
                .map(|(_, s)| (s.member_forces.clone(), s.panel_moments.clone())),
        };
        if let Some((member_forces, panel_moments)) = displayed {
            bundle.member_forces = member_forces;
            bundle.panel_moments = panel_moments;
        }
        self.core.scoped.results = Some(bundle);
        self.core.scoped.last_static = Some(display);
        self.ui.scoped.nav.focus_result = Some(display);
        self.core.scoped.staleness.mark_fresh();
        self.run_design_check();

        if !errors.is_empty() {
            self.report_error(format!("{} 件でエラー: {}", errors.len(), errors[0]));
        }
    }

    pub(in crate::app) fn remove_excluded_static_results(
        &mut self,
        excluded: &(Vec<StaticCaseKey>, Vec<String>),
    ) {
        if excluded.0.is_empty() && excluded.1.is_empty() {
            return;
        }
        let Some(bundle) = self.core.scoped.results.as_mut() else {
            return;
        };
        let old_names: Vec<_> = bundle.combos.iter().map(|(name, _)| name.clone()).collect();
        let remap = |key: Option<StaticKey>| match key {
            Some(StaticKey::Case(key)) if excluded.0.contains(&key) => None,
            Some(StaticKey::Combo(index)) => old_names.get(index).and_then(|name| {
                (!excluded.1.contains(name)).then(|| {
                    let removed_before = old_names[..index]
                        .iter()
                        .filter(|name| excluded.1.contains(name))
                        .count();
                    StaticKey::Combo(index - removed_before)
                })
            }),
            other => other,
        };
        let invalid_display =
            self.core.scoped.last_static.is_some() && remap(self.core.scoped.last_static).is_none();
        self.core.scoped.last_static = remap(self.core.scoped.last_static);
        self.ui.scoped.nav.focus_result = remap(self.ui.scoped.nav.focus_result);
        #[cfg(feature = "gui")]
        for view in [
            &mut self.ui.view.viewport,
            &mut self.ui.view.workspace.secondary,
        ] {
            let remapped = remap(view.static_key);
            if view.static_key.is_some() && remapped.is_none() {
                view.static_unavailable = true;
            }
            view.static_key = remapped;
        }
        let excluded_input = |key: &ResultInputKey| match key {
            ResultInputKey::Static(key) => excluded.0.contains(key),
            ResultInputKey::Combo(name) => excluded.1.contains(name),
            _ => false,
        };
        let invalid_design = bundle.design_source.as_ref().is_some_and(excluded_input);
        bundle.statics.retain(|(key, _)| !excluded.0.contains(key));
        bundle.combos.retain(|(name, _)| !excluded.1.contains(name));
        bundle.input_records.retain(|(key, _)| !excluded_input(key));
        if invalid_display {
            bundle.member_forces.clear();
            bundle.panel_moments.clear();
        }
        if invalid_display || invalid_design {
            bundle.clear_design_results();
        }
        if !bundle.has_analysis_results() {
            bundle.analysis_contract_version = None;
        }
    }

    /// 一括解析をバックグラウンドスレッドで実行する。
    /// UI スレッドをブロックしないよう重い解析を逃がす。
    /// 既にジョブが実行中の場合は何もしない（last_error に案内文を設定）。
    pub fn start_static_all_job(&mut self) {
        if !self.begin_analysis_job() {
            if self.core.scoped.job.is_none() && self.studies.running.is_none() {
                self.invalidate_static_all_targets();
            }
            return;
        }
        if self.core.model.load_cases.is_empty() {
            self.invalidate_static_all_targets();
            self.report_error("荷重ケースがありません。荷重タブで作成してください。");
            return;
        }
        let model = self.core.model.clone();
        let steel_route_two = self.core.analysis_cfg.steel_route_two;
        self.spawn_analysis_job("一括解析", move || {
            JobResult::StaticAll(Self::run_compute(|| {
                compute_static_all(model, steel_route_two)
            }))
        });
    }

    /// 表示用の静的解析結果。ナビゲータの選択が無効なら最後に採用した結果を返す。
    pub fn current_static(&self) -> Option<&sepika_solver::statics::linear::StaticOnce> {
        self.ui
            .scoped
            .nav
            .focus_result
            .and_then(|key| self.static_result(key))
            .or_else(|| self.static_result(self.core.scoped.last_static?))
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
            StaticKey::Combo(idx) => bundle.combos.get(idx).map(|(_, s)| s),
        }
    }

    /// 結果表示の対象を切り替える（ナビゲータ・結果タブの選択ドロップダウン共通）。
    ///
    /// 応力図と検定対象を選択結果へ差し替え、保存係数・種別で検定状態を再判定する。
    /// 該当キーの解析結果がない場合は何もしない。
    pub fn select_displayed_result(&mut self, key: StaticKey) {
        let resolved = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|bundle| match key {
                StaticKey::Case(case_key) => bundle
                    .statics
                    .iter()
                    .find(|(k, _)| *k == case_key)
                    .map(|(_, s)| (s.member_forces.clone(), s.panel_moments.clone())),
                StaticKey::Combo(idx) => bundle
                    .combos
                    .get(idx)
                    .map(|(_, s)| (s.member_forces.clone(), s.panel_moments.clone())),
            });
        let Some((member_forces, panel_moments)) = resolved else {
            return;
        };
        self.ui.scoped.nav.focus_result = Some(key);
        #[cfg(feature = "gui")]
        {
            self.active_viewport_mut().static_key = Some(key);
            self.active_viewport_mut().static_unavailable = false;
        }
        self.core.scoped.last_static = Some(key);
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.member_forces = member_forces;
            bundle.panel_moments = panel_moments;
        }
        if self.core.scoped.results.as_ref().is_some_and(|r| {
            r.design_contract_version == Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
        }) {
            self.run_design_check();
        }
    }

    /// 同期済みの EX/EY ケースを線形静的解析し、結果を格納する。
    /// 結果は `StaticCaseKey::Seismic(dir)` に格納するため、X/Y 双方の地震静的結果
    /// および任意のユーザー荷重ケースの結果と衝突せず共存できる。
    /// 準備計算 `ensure_preparation` が Ai 荷重を同期する。
    pub fn run_seismic(&mut self, dir: SeismicDir) {
        if self.studies.running.is_some() {
            self.report_error("解析実行中です");
            return;
        }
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
            self.report_error("地震荷重ケースがありません");
            return;
        };
        if let Err(msg) = self.check_seismic_period_for_synced_case(lc) {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.report_error(msg);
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
        if self.core.scoped.job.is_none() && self.studies.running.is_none() {
            if let Some(id) = self.seismic_case_id(dir) {
                self.invalidate_missing_lateral_results(&[id]);
            }
        }
        if !ready {
            if self.core.scoped.job.is_none() && self.studies.running.is_none() {
                self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            }
            return;
        }
        let Some(lc) = self.seismic_case_id(dir) else {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.report_error("地震荷重ケースがありません");
            return;
        };
        if let Err(msg) = self.check_seismic_period_for_synced_case(lc) {
            self.invalidate_static_key(StaticCaseKey::Seismic(dir));
            self.report_error(msg);
            return;
        }
        let model = self.core.model.clone();
        self.spawn_analysis_job("地震静的解析", move || JobResult::StaticCase {
            key: StaticCaseKey::Seismic(dir),
            res: Self::run_compute(|| {
                sepika_job::compute::compute_linear_static(model, lc).map_err(|e| e.to_string())
            }),
        });
    }

    pub(crate) fn seismic_case_id(&self, dir: SeismicDir) -> Option<LoadCaseId> {
        self.core
            .model
            .load_cases
            .iter()
            .find(|case| sepika_job::static_analysis::standard_seismic_direction(case) == Some(dir))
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
    fn removing_only_the_navigation_target_preserves_the_selected_design() {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        app.load_model(model);
        app.run_linear_static(LoadCaseId(1));
        app.run_linear_static(LoadCaseId(0));
        app.run_design_check();
        let selected = app.current_static().unwrap().disp.clone();
        let checks =
            bincode::serialize(&app.current_design_results().unwrap().member_checks).unwrap();
        let other = StaticCaseKey::User(LoadCaseId(1));
        assert!(app.static_result(StaticKey::Case(other)).is_some());
        app.ui.scoped.nav.focus_result = Some(StaticKey::Case(other));
        assert_eq!(
            app.selected_design_source(),
            Some(ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))))
        );
        app.remove_excluded_static_results(&(vec![other], Vec::new()));
        assert_eq!(app.ui.scoped.nav.focus_result, None);
        assert_eq!(app.current_static().unwrap().disp, selected);
        assert_eq!(
            bincode::serialize(&app.current_design_results().unwrap().member_checks).unwrap(),
            checks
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

    fn lifecycle_app() -> App {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.core.model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Other;
        for (name, id) in [("依存", LoadCaseId(0)), ("保持", LoadCaseId(1))] {
            app.core
                .model
                .combinations
                .push(sepika_core::model::LoadCombination {
                    name: name.into(),
                    terms: vec![(id, 1.0)],
                });
        }
        app.run_static_all();
        assert!(app.core.scoped.last_error.is_none());
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let unrelated = bundle.statics[0].1.clone();
        bundle
            .statics
            .push((StaticCaseKey::User(LoadCaseId(99)), unrelated.clone()));
        bundle.combos.push(("対象外".into(), unrelated));
        app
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
        assert!(bundle.member_forces.is_empty());
        assert!(bundle.member_checks.is_empty());
    }

    #[test]
    fn combo_failure_only_removes_that_combo_and_remaps_retained_selection() {
        let mut app = lifecycle_app();
        app.select_displayed_result(StaticKey::Combo(1));
        let before = app.current_static().unwrap().disp.clone();
        let forces = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_forces
            .clone();
        app.apply_combo_result("依存".into(), Err("組合せ求解失敗".into()));
        assert_eq!(app.core.scoped.last_static, Some(StaticKey::Combo(0)));
        assert_eq!(app.ui.scoped.nav.focus_result, Some(StaticKey::Combo(0)));
        assert_eq!(app.current_static().unwrap().disp, before);
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert_eq!(bundle.member_forces, forces);
        assert!(bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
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
                "依存".into(),
                "依存ケース失敗".into(),
            ));
            if partial {
                batch.cases.push((LoadCaseId(1), success.clone()));
                batch.combos.push(("保持".into(), success));
            } else {
                batch
                    .failures
                    .push(StaticFailure::Case(LoadCaseId(1), "単体失敗".into()));
                batch.failures.push(StaticFailure::Combination(
                    "保持".into(),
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
        assert_eq!(app.current_static().unwrap().disp, bundle.combos[0].1.disp);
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

    #[test]
    fn excluded_tip_results_clear_selected_cache_even_without_new_success() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        for name in ["除外対象", "保持対象"] {
            app.core
                .model
                .combinations
                .push(sepika_core::model::LoadCombination {
                    name: name.into(),
                    terms: vec![(LoadCaseId(0), 1.0)],
                });
        }
        app.run_static_all();
        app.select_displayed_result(StaticKey::Combo(0));
        assert!(!app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_forces
            .is_empty());
        app.apply_static_all_result(Ok(StaticAllComputed {
            failures: vec![StaticFailure::Combination(
                "除外対象".into(),
                "水平力がありません".into(),
            )],
            ..Default::default()
        }));
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert_eq!(bundle.combos.len(), 1);
        assert_eq!(bundle.combos[0].0, "保持対象");
        assert!(bundle.member_forces.is_empty());
        assert!(bundle.member_checks.is_empty());
        assert!(app.core.scoped.last_static.is_none());
        assert!(app.ui.scoped.nav.focus_result.is_none());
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
        model.stress_cfg.tension_only_iteration = true;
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
        for kind in [ElementKind::Beam, ElementKind::Brace { tension_only: true }] {
            let factor = if matches!(kind, ElementKind::Brace { .. }) {
                1e-12
            } else {
                1e-6
            };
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

    #[test]
    fn gui_tension_case_superposition_remains_unchecked() {
        use sepika_core::model::{LoadCaseKind, LoadCombination};
        let mut app = settings_app(sepika_core::model::ElementKind::Brace { tension_only: true });
        let mut live = app.core.model.load_cases[0].clone();
        live.id = LoadCaseId(1);
        live.kind = LoadCaseKind::Live;
        live.nodal[0].values[2] = 1000.0;
        app.core.model.load_cases.push(live);
        app.core.model.combinations.push(LoadCombination {
            name: "G+P".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        });
        app.run_combination(0);
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(!bundle.member_checks.is_empty());
        assert!(bundle.member_checks.iter().flat_map(|row| &row.positions).all(|row| matches!(&row.outcome, sepika_design_jp::CheckOutcome::Skipped { reason } if reason.contains("引張専用ブレースの別ケース合成"))));
    }
}

#[cfg(test)]
mod static_analysis_failure_tests {
    use super::static_analysis_settings_tests::cycling_brace_model;
    use super::*;

    #[test]
    fn gui_actual_nonconvergence_single_batch_background_and_save_do_not_revive_success() {
        for mode in 0..4 {
            let mut model = cycling_brace_model();
            let mut zero = model.load_cases[0].clone();
            zero.id = LoadCaseId(1);
            zero.name = "zero".into();
            zero.nodal.clear();
            model.load_cases.push(zero);
            model.stress_cfg.tension_only_iteration = false;
            let mut app = App::default();
            app.load_model(model);
            app.run_linear_static(LoadCaseId(0));
            assert!(app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .statics
                .iter()
                .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
            app.run_linear_static(LoadCaseId(1));
            app.select_displayed_result(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
            let failed = StaticCaseKey::User(LoadCaseId(0));
            let old_bundle = app.core.scoped.results.as_ref().unwrap();
            assert_eq!(
                old_bundle.design_source,
                Some(ResultInputKey::Static(failed))
            );
            assert!(old_bundle.has_design_results());
            let retained_input = app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .input_records
                .iter()
                .find(|(key, _)| *key == ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(1))))
                .unwrap()
                .clone();
            app.core.model.stress_cfg.tension_only_iteration = true;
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
            let error = app.core.scoped.last_error.as_ref().unwrap();
            assert!(
                error.contains("cycling-braces") && error.contains("50"),
                "{error}"
            );
            let bundle = app.core.scoped.results.as_ref().unwrap();
            assert_ne!(bundle.design_source, Some(ResultInputKey::Static(failed)));
            assert!(!bundle.statics.iter().any(|(key, _)| *key == failed));
            assert!(!bundle
                .input_records
                .iter()
                .any(|(key, _)| *key == ResultInputKey::Static(failed)));
            assert!(bundle
                .statics
                .iter()
                .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(1))));
            if mode < 2 {
                assert!(bundle.input_records.contains(&retained_input));
                assert!(!bundle.has_design_results());
                assert!(bundle.design_contract_version.is_none());
                assert!(!bundle
                    .input_records
                    .iter()
                    .any(|(key, _)| *key == ResultInputKey::Design));
            }
            app.run_linear_static(LoadCaseId(1));
            assert!(app.core.scoped.last_error.is_none());
            assert!(!app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .statics
                .iter()
                .any(|(key, _)| *key == failed));
            let path = std::env::temp_dir().join(format!(
                "sepika-595-cycle-{}-{mode}.ovika",
                std::process::id()
            ));
            app.save_project_to(path.clone());
            assert!(app.core.scoped.last_error.is_none());
            let mut loaded = App::default();
            loaded.open_project_from(path.clone());
            assert!(loaded.core.scoped.last_error.is_none());
            let bundle = loaded.core.scoped.results.as_ref().unwrap();
            assert_ne!(bundle.design_source, Some(ResultInputKey::Static(failed)));
            assert!(!bundle.statics.iter().any(|(key, _)| *key == failed));
            assert!(!bundle
                .input_records
                .iter()
                .any(|(key, _)| *key == ResultInputKey::Static(failed)));
            assert_ne!(
                loaded.core.scoped.last_static,
                Some(StaticKey::Case(failed))
            );
            std::fs::remove_file(path).unwrap();
        }
    }
}

#[cfg(all(test, feature = "gui"))]
mod workspace_result_tests {
    use super::*;

    #[test]
    fn issue975_combination_removal_preserves_each_view_and_never_substitutes_the_next_result() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        let make = |value| sepika_solver::statics::linear::StaticOnce {
            story_shears: None,
            story_rigidity: Vec::new(),
            wall_shares: Vec::new(),
            parallel_seismic: None,
            disp: vec![[value; 6]; 4],
            member_forces: Vec::new(),
            panel_moments: Vec::new(),
            girder_column_face_forces: Vec::new(),
            rc_column_face_forces: Vec::new(),
            steel_panel_column_face_forces: Vec::new(),
            column_end_axial_forces: Vec::new(),
            column_end_horizontal_forces: Vec::new(),
        };
        app.core.scoped.results = Some(ResultsBundle {
            combos: vec![
                ("A".into(), make(1.0)),
                ("B".into(), make(2.0)),
                ("C".into(), make(3.0)),
            ],
            ..Default::default()
        });
        app.ui.view.viewport.static_key = Some(StaticKey::Combo(1));
        app.ui.view.workspace.secondary.static_key = Some(StaticKey::Combo(2));
        app.core.scoped.last_static = Some(StaticKey::Combo(2));
        app.remove_excluded_static_results(&(Vec::new(), vec!["A".into()]));
        assert_eq!(
            app.ui.view.viewport.current_static(&app).unwrap().disp[0][0],
            2.0
        );
        assert_eq!(
            app.ui
                .view
                .workspace
                .secondary
                .current_static(&app)
                .unwrap()
                .disp[0][0],
            3.0
        );
        app.remove_excluded_static_results(&(Vec::new(), vec!["B".into()]));
        assert!(app.ui.view.viewport.current_static(&app).is_none());
        assert!(app.ui.view.viewport.static_unavailable);
        assert_eq!(
            app.ui
                .view
                .workspace
                .secondary
                .current_static(&app)
                .unwrap()
                .disp[0][0],
            3.0
        );
    }
}
