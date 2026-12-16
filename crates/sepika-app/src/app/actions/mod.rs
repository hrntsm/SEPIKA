//! `App` のアクション（解析実行・モデル操作）メソッド。
//!
//! 責務ごとのサブモジュール:
//! - [`design`] — 許容・終局・保有水平耐力・床内検定
//! - [`io`] — プロジェクト 入出力とモデル読込
//! - [`loads`] — 荷重ケース自動同期・床荷重分配
//! - [`linear_static`] — 線形静的解析（荷重ケース・組合せ・一括・地震静的）
//! - [`eigen`] — 固有値解析
//! - [`pushover`] — 増分解析
//! - [`time_history`] — 時刻歴応答解析
//! - [`wave_library`] — 時刻歴応答解析の波形ライブラリ（登録・選択実行）

use super::*;

pub(crate) mod design;
mod eigen;
mod io;
mod linear_static;
mod loads;
mod lumped_mass;
mod pushover;
mod time_history;
mod wave_library;
#[cfg(test)]
pub(crate) use io::{needs_recording_confirm, SAVE_RECORDING_CONFIRM_BYTES};

use sepika_job::static_analysis::{empty_lateral_case_in_combo, is_empty_lateral_case};

const PENDING_PLATE_LOSS: &str = "版・入力荷重の変更について確認を待っています";

/// 解析スレッドの panic（`catch_unwind` の戻り値）を利用者向けエラーメッセージへ
/// 変換する。`panic!`・`assert` 系のメッセージ（`String`／`&str` ペイロード）が
/// 取れる場合は本文へ含める。定型文だけでは利用者が原因（入力不備か
/// プログラム不具合か）にたどり着けず、不具合報告からの診断もできないため。
fn analysis_panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    let detail = payload
        .downcast_ref::<String>()
        .map(String::as_str)
        .or_else(|| payload.downcast_ref::<&str>().copied());
    match detail {
        Some(d) => {
            format!("解析スレッドが異常終了しました（プログラムの不具合の可能性があります）: {d}")
        }
        None => {
            "解析スレッドが異常終了しました（プログラムの不具合の可能性があります）。".to_string()
        }
    }
}

impl App {
    pub fn undo_action(&mut self) {
        if self.core.scoped.undo.can_undo() {
            let previous_lumped_intervals = self.core.model.lumped_skeleton_intervals.clone();
            self.core.scoped.undo.undo(&mut self.core.model);
            if previous_lumped_intervals != self.core.model.lumped_skeleton_intervals {
                self.invalidate_lumped_mass_view();
            }
            self.notify(Change::HistoryChanged);
            self.mark_edit();
        }
    }

    pub fn redo_action(&mut self) {
        if self.core.scoped.undo.can_redo() {
            let revision = self.core.scoped.undo.revision();
            let previous_lumped_intervals = self.core.model.lumped_skeleton_intervals.clone();
            self.core.scoped.undo.redo(&mut self.core.model);
            if previous_lumped_intervals != self.core.model.lumped_skeleton_intervals {
                self.invalidate_lumped_mass_view();
            }
            if self.core.scoped.undo.revision() == revision {
                if let Some(reason) = self.core.scoped.undo.last_error().map(str::to_owned) {
                    self.report_error(reason);
                }
                return;
            }
            self.core.scoped.last_error = None;
            self.notify(Change::HistoryChanged);
            self.mark_edit();
        }
    }

    fn mark_edit(&mut self) {
        if self.core.scoped.undo.affects_calculation()
            && self.core.scoped.undo.combinations_changed()
            && self.refresh_edited_combinations()
        {
            let staleness = &mut self.core.scoped.staleness;
            staleness.mark_non_calc_edited();
            staleness.diagnostics_stale = true;
            staleness.design_stale = true;
        } else if self.core.scoped.undo.affects_calculation() {
            self.core.scoped.staleness.mark_edited();
        } else {
            self.core.scoped.staleness.mark_non_calc_edited();
            if self
                .core
                .scoped
                .results
                .as_ref()
                .is_some_and(ResultsBundle::has_design_results)
                && self.require_design_input().is_err()
            {
                self.core.scoped.staleness.design_stale = true;
            }
        }
    }

    /// 編集が適用されたときだけモデル由来の結果と準備計算を陳腐化する。
    pub fn apply_model_edit(&mut self, command: Box<dyn sepika_edit::EditCommand>) -> bool {
        self.try_apply_model_edit(command).unwrap_or(false)
    }

    /// 反映済みは真、変更なしは偽、拒否・確認待ちは理由を返す。
    pub fn try_apply_model_edit(
        &mut self,
        command: Box<dyn sepika_edit::EditCommand>,
    ) -> Result<bool, String> {
        if self.core.scoped.pending_plate_loss_edit.is_some() {
            return Err(PENDING_PLATE_LOSS.into());
        }
        match sepika_edit::preview_plate_assignment_loss(&self.core.model, command.as_ref()) {
            Err(reason) => return self.reject_edit(reason),
            Ok(loss) if command.changes_assignment_boundaries() && !loss.is_empty() => {
                self.core.scoped.pending_plate_loss_edit = Some((
                    command,
                    loss.description(),
                    self.core.scoped.undo.revision(),
                ));
                return Err(PENDING_PLATE_LOSS.into());
            }
            Ok(_) => {}
        }
        self.commit_model_edit(command, false)
    }

    /// 一括編集を一度の Undo で取り消せる単位として適用する。版や入力荷重を失う操作は拒否する。
    pub fn apply_edits_preserving_assignments(
        &mut self,
        mut children: Vec<Box<dyn sepika_edit::EditCommand>>,
        label: &str,
    ) -> Result<bool, String> {
        if self.core.scoped.pending_plate_loss_edit.is_some() {
            return Err(PENDING_PLATE_LOSS.into());
        }
        let command = match children.len() {
            0 => return Ok(false),
            1 => children.pop().unwrap(),
            _ => Box::new(sepika_edit::CompositeCommand {
                label: label.into(),
                children,
            }),
        };
        self.commit_model_edit(command, true)
    }

    pub fn resolve_plate_loss_edit(&mut self, confirmed: bool) {
        let Some((command, message, revision)) = self.core.scoped.pending_plate_loss_edit.take()
        else {
            return;
        };
        if confirmed {
            let same_loss =
                sepika_edit::preview_plate_assignment_loss(&self.core.model, command.as_ref())
                    .is_ok_and(|loss| loss.description() == message);
            if self.core.scoped.undo.revision() == revision && same_loss {
                let _ = self.commit_model_edit(command, false);
            } else {
                self.apply_model_edit(command);
            }
        }
    }

    fn commit_model_edit(
        &mut self,
        command: Box<dyn sepika_edit::EditCommand>,
        preserve_assignments: bool,
    ) -> Result<bool, String> {
        let previous_lumped_intervals = self.core.model.lumped_skeleton_intervals.clone();
        let changes_boundaries = command.changes_assignment_boundaries();
        let undo = &mut self.core.scoped.undo;
        let applied = if preserve_assignments {
            undo.run_preserving_plate_assignments(&mut self.core.model, command)
        } else {
            undo.run(&mut self.core.model, command)
        };
        if let Some(reason) = undo.last_error().map(str::to_owned) {
            if preserve_assignments {
                self.report_error(&reason);
                return Err(reason);
            }
            return self.reject_edit(reason);
        }
        if applied {
            self.mark_edit();
            if previous_lumped_intervals != self.core.model.lumped_skeleton_intervals {
                self.invalidate_lumped_mass_view();
            }
            self.notify(Change::Edited {
                boundaries: changes_boundaries,
            });
        }
        Ok(applied)
    }

    fn reject_edit(&mut self, reason: String) -> Result<bool, String> {
        self.report_error(format!("モデル・履歴は未更新: {reason}"));
        Err(reason)
    }

    /// エラーを `last_error`（ステータスバー表示）とログの両方へ反映する。
    pub fn report_error(&mut self, msg: impl Into<String>) {
        let msg = msg.into();
        self.core.log.push(LogLevel::Error, msg.clone());
        self.core.scoped.last_error = Some(msg);
        self.notify(Change::Error);
    }

    /// エラーではないが利用者に知らせたい注意事項を `last_notice` とログの
    /// 両方へ反映する。処理は継続してよい事項のため、エラーと異なりログパネルの
    /// 自動オープンはしない。
    pub fn report_notice(&mut self, msg: impl Into<String>) {
        let msg = msg.into();
        self.core.log.push(LogLevel::Notice, msg.clone());
        self.core.scoped.last_notice = Some(msg);
    }

    fn append_analysis_notice(&mut self, notice: String) {
        self.core.log.push(LogLevel::Notice, notice.clone());
        match &mut self.core.scoped.last_notice {
            Some(previous) => {
                previous.push('\n');
                previous.push_str(&notice);
            }
            None => self.core.scoped.last_notice = Some(notice),
        }
    }

    /// ログのみに残す情報（ジョブの開始・完了など）。
    pub fn report_info(&mut self, msg: impl Into<String>) {
        self.core.log.push(LogLevel::Info, msg.into());
    }

    /// 荷重組合せの自動生成に固有のエラー。ステータスバー・ログ
    /// （[`Self::report_error`]）に加え、荷重組合せ欄にだけ出す専用スロット
    /// `combo_error` へも反映する（`last_error` は共用の単一スロットのため、
    /// 組合せ欄へそのまま出すと他の操作のエラーが無関係な欄に現れる）。
    pub fn report_combo_error(&mut self, msg: impl Into<String>) {
        let msg = msg.into();
        self.core.scoped.combo_error = Some(msg.clone());
        self.report_error(msg);
    }

    /// 柱位置から通り芯を自動生成してモデルへ反映する（モデルタブ「通り芯」の操作）。
    ///
    /// 通り芯は構造計算に用いないため、**準備計算の一部ではなく利用者が明示的に
    /// 実行する操作**とし、解析結果・設計結果も陳腐化させない
    /// （[`Staleness::mark_non_calc_edited`](crate::app::Staleness::mark_non_calc_edited)）。
    /// 生成規則は [`sepika_core::axis_gen`] を参照。手動作成・
    /// 利用者が改名した通り（`AxisSource::Manual`）は保護される。
    pub fn generate_axes_action(&mut self) {
        use sepika_core::model::AxisSource;
        self.core.scoped.last_error = None;
        self.core.scoped.last_notice = None;
        let axes = sepika_core::axis_gen::generate_axes(&self.core.model);
        if axes == self.core.model.axes {
            self.report_notice("通り芯は既に最新です（柱位置から作られる通りに変更はありません）");
            return;
        }
        let n_auto = axes
            .iter()
            .flat_map(|g| &g.axes)
            .filter(|a| a.source == AxisSource::Auto)
            .count();
        let n_manual = axes
            .iter()
            .flat_map(|g| &g.axes)
            .filter(|a| a.source == AxisSource::Manual)
            .count();
        if !self.apply_model_edit(Box::new(sepika_edit::ReplaceAxes { axes })) {
            return;
        }
        if n_auto == 0 {
            self.report_notice(
                "柱が見つからないため通り芯を生成できませんでした（自動生成の対象は柱の材端節点です）",
            );
        } else {
            self.report_notice(format!(
                "通り芯を生成しました（自動 {n_auto} 本・保持 {n_manual} 本）"
            ));
        }
    }

    /// 解析前に剛域を自動算定してモデルへ反映する（解析前に1回適用する）。`sepika_element::frame::beam::apply_auto_rigid_zones`
    /// は `ZoneSource::Auto` の端のみ更新し `Manual` 端を保護するため、
    /// 各解析エントリの先頭で毎回呼んでも冪等で安全。
    pub(crate) fn apply_rigid_zones_for_analysis(&mut self) -> Result<(), String> {
        self.core.scoped.generated_panels =
            sepika_job::prepare::apply_rigid_zones_and_panels(&mut self.core.model)?;
        Ok(())
    }

    /// 全解析エントリ共通の前処理（同期実行・バックグラウンドジョブ共通）。
    /// 並列度設定 → エラー/通知クリア → 準備計算（剛域・仕口パネルの反映と
    /// 荷重同期。冪等・ハッシュ判定でスキップされる）。
    ///
    /// 解析の入口は必ず本メソッドを通ること。
    fn begin_analysis(&mut self) -> bool {
        self.core.analysis_cfg.apply_parallelism();
        self.core.scoped.last_error = None;
        self.core.scoped.last_notice = None;
        self.reject_result_contracts();
        self.ensure_preparation();
        self.core.scoped.last_error.is_none()
    }

    /// バックグラウンドジョブ共通の入口ガード＋前処理。
    /// ジョブ実行中なら案内を出して `false` を返す（呼び出し側は即 return）。
    pub(crate) fn begin_analysis_job(&mut self) -> bool {
        if self.core.scoped.job.is_some() {
            self.report_error("解析実行中です");
            return false;
        }
        self.begin_analysis()
    }
    /// パニックを解析エラーへ変換して計算を実行する（ジョブスレッド用）。
    fn run_compute<T>(f: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(f))
            .unwrap_or_else(|p| Err(analysis_panic_message(p.as_ref())))
    }

    /// バックグラウンド計算を開始する。完了通知では工程・配置を変更しない。
    fn spawn_analysis_job(
        &mut self,
        kind: AnalysisJobKind,
        work: impl FnOnce() -> JobResult + Send + 'static,
    ) {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(work());
        });
        self.core.scoped.job = Some(AnalysisJob {
            reference_source: self.input_reference(),
            kind,
            started: std::time::SystemTime::now(),
            input: self.job_input(),
            rx,
        });
        self.report_info(format!("⏳ {} を開始", kind.label()));
    }

    /// 入力済みの FL・ΔSL から重量と自動荷重を Undo 可能な一括更新として採用する。
    /// 階名・床レベル・種別・手入力重量は保持し、無変更時は再生成しない。
    pub fn generate_stories_action(&mut self) {
        self.core.scoped.last_error = None;
        self.core.scoped.last_notice = None;
        self.sync_prepared_model(true);
    }

    /// 荷重ケースから標準組合せを生成し、undo 可能に一括追加する
    /// （`sepika_core::load_combo::standard_combinations`・`AddCombination` を使用）。
    ///
    /// 固定（Dead）・積載（Live）・積雪（Snow）は種別の先頭 1 件を用いる。
    /// 地震は、準備計算が自動生成する標準ケース名（`EX`/`EY`）で方向を判別する
    /// （種別だけでは X・Y を区別できない）。標準名のケースがなければ割り当てない
    /// （方向不明の地震ケースを機械的に EX とみなさない）。
    ///
    /// 風荷重は算定・生成の対象外のため、暴風の組合せは生成しない。
    ///
    /// Dead/Live のいずれかが見つからない場合は組合せを生成せず `last_error` を設定する。
    pub fn auto_generate_combinations_action(&mut self) {
        use sepika_core::model::{LoadCaseKind, EX_CASE_NAME, EY_CASE_NAME};

        self.core.scoped.last_error = None;
        self.core.scoped.combo_error = None;
        let find_first = |kind: LoadCaseKind| {
            self.core
                .model
                .load_cases
                .iter()
                .find(|lc| lc.kind == kind)
                .map(|lc| lc.id)
        };
        let find_named = |name: &str, kind: LoadCaseKind| {
            self.core
                .model
                .load_cases
                .iter()
                .find(|lc| lc.name == name && lc.kind == kind)
                .map(|lc| lc.id)
        };
        let Some(dl) = find_first(LoadCaseKind::Dead) else {
            self.report_combo_error("種別「固定荷重」の荷重ケースが見つかりません");
            return;
        };
        let Some(ll) = find_first(LoadCaseKind::Live) else {
            self.report_combo_error("種別「積載荷重(架構用)」の荷重ケースが見つかりません");
            return;
        };
        let snow = find_first(LoadCaseKind::Snow);

        self.generate_combinations(
            dl,
            ll,
            find_named(EX_CASE_NAME, LoadCaseKind::Seismic),
            find_named(EY_CASE_NAME, LoadCaseKind::Seismic),
            snow,
        );
    }

    /// 選択した荷重ケースと現在の積雪条件から標準組合せを追加する。
    pub fn generate_combinations(
        &mut self,
        dl: LoadCaseId,
        ll: LoadCaseId,
        seismic_x: Option<LoadCaseId>,
        seismic_y: Option<LoadCaseId>,
        snow: Option<LoadCaseId>,
    ) {
        self.core.scoped.combo_error = None;
        let input = sepika_core::load_combo::ComboInput {
            dl,
            ll,
            seismic_x,
            seismic_y,
            snow,
            heavy_snow_zone: self.core.analysis_cfg.heavy_snow_zone,
            snow_factors: Some(sepika_core::load_combo::SnowFactors {
                delta1: self.core.analysis_cfg.snow_delta1,
                delta3: self.core.analysis_cfg.snow_delta3,
            }),
        };
        for combo in sepika_core::load_combo::standard_combinations(&input) {
            self.apply_model_edit(Box::new(sepika_edit::AddCombination { combo }));
        }
    }

    /// 実行中のジョブの完了を確認し、完了していれば結果を適用する。
    /// 成功/失敗いずれかで結果を受信できた場合、またはスレッド異常終了時は
    /// `job` を `None` に戻し `true` を返す。まだ実行中なら `false` を返す。
    pub fn poll_job(&mut self) -> bool {
        let recv = match &self.core.scoped.job {
            Some(job) => job.rx.try_recv(),
            None => return false,
        };
        match recv {
            Ok(result) => {
                let job = self.core.scoped.job.take();
                if job.as_ref().is_some_and(|j| j.input != self.job_input()) {
                    self.report_error("計算中にモデル・計算設定が変更されたため、旧入力の解析結果を破棄しました。必要な解析を再実行してください。");
                    return true;
                }
                let (label, elapsed_secs) = job
                    .as_ref()
                    .map(|j| {
                        (
                            j.kind.label(),
                            j.started.elapsed().unwrap_or_default().as_secs_f64(),
                        )
                    })
                    .unwrap_or(("解析", 0.0));
                self.core.scoped.applying_result_source =
                    job.as_ref().map(|job| job.reference_source.clone());

                // 古い無関係のエラーが残ると、成功結果を適用しても完了ログが抑止される。
                self.core.scoped.last_error = None;
                self.apply_job_result(result);
                self.core.scoped.applying_result_source = None;
                // 失敗ログは各apply処理で記録済みなので、ここでも記録すると二重になる。
                if self.core.scoped.last_error.is_none() {
                    self.report_info(format!("✅ {} が完了 ({:.1}s)", label, elapsed_secs));
                }
                true
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => false,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.core.scoped.job = None;
                self.report_error("解析スレッドが異常終了しました（結果を受信できませんでした）。");
                true
            }
        }
    }

    /// モデル整合性チェック（診断）を実行し `self.core.scoped.diagnostics` を再構築する。
    /// 下ドック「診断」タブを開いたとき／「再チェック」ボタン押下時のみ呼ばれる
    /// 想定で、解析等の重い処理は行わない。
    ///
    /// 計算量は概ね O(部材数)。ただし耐震壁と周辺架構の種別照合だけは壁 1 枚ごとに
    /// 周辺部材を走査するため O(壁数 × 部材数) になる（解析前チェックが元から
    /// 払っているのと同じコスト）。これ以上重い検査を足す場合は、診断タブを開くたびに
    /// 走ることを踏まえて遅延評価の粒度から見直すこと。
    pub fn run_diagnostics(&mut self) {
        let mut diags = Vec::new();

        // 診断と解析前チェックの検査を分けると、一方だけに検査項目が追加されて判定が食い違う。
        // 入力モデルには壁解析要素がないため、そのままでは耐震壁と周辺架構の種別不整合を診断できない。
        // 壁展開で追加される番号が、実在しない部材への属性の参照先と一致することがある。
        let model = &self.core.model;
        let expanded;
        let diagnostic_model = if model.validate_damper_attr_refs().is_err()
            || model.validate_wall_attr_refs().is_err()
        {
            model
        } else {
            expanded = sepika_core::wall_expand::with_wall_elements(model);
            &expanded
        };
        for issue in sepika_solver::statics::analysis::precheck::model_issues(diagnostic_model) {
            push_issue_diagnostics(&mut diags, issue);
        }

        // 空の水平力ケースを見逃すと、組合せの水平力項が黙ってゼロになる。
        for combo in &self.core.model.combinations {
            if let Some(name) = empty_lateral_case_in_combo(model, combo) {
                diags.push(Diagnostic {
                    severity: DiagSeverity::Warning,
                    message: format!(
                        "荷重組合せ「{}」が参照する荷重ケース「{}」に水平力がありません\
                         （準備計算で生成できます）",
                        combo.name, name
                    ),
                    target: None,
                });
            }
        }

        for lc in &self.core.model.load_cases {
            if lc.nodal.is_empty() && lc.member.is_empty() {
                diags.push(Diagnostic {
                    severity: DiagSeverity::Info,
                    message: format!("荷重ケース「{}」に荷重が定義されていません", lc.name),
                    target: None,
                });
            }
        }

        self.core.scoped.diagnostics = diags;
        self.core.scoped.staleness.diagnostics_stale = false;
    }

    /// 診断結果の件数集計（Error数, Warning数）。タブラベル・ステータス表示用。
    pub fn diagnostics_counts(&self) -> (usize, usize) {
        let errors = self
            .core
            .scoped
            .diagnostics
            .iter()
            .filter(|d| d.severity == DiagSeverity::Error)
            .count();
        let warnings = self
            .core
            .scoped
            .diagnostics
            .iter()
            .filter(|d| d.severity == DiagSeverity::Warning)
            .count();
        (errors, warnings)
    }
}

impl App {
    /// 未設定の割当領域があれば確認待ちにし、承認後に解析を開始する。
    pub fn request_analysis(&mut self, pending: PendingAnalysis) {
        self.core.scoped.last_error = None;
        self.ensure_preparation();
        if self.core.scoped.last_error.is_some() {
            if self.core.scoped.job.is_none() {
                match pending {
                    PendingAnalysis::StaticTarget(StaticTarget::Case(id)) => {
                        self.invalidate_static_cases(&[id]);
                    }
                    PendingAnalysis::StaticTarget(StaticTarget::Combo(index)) => {
                        self.invalidate_static_combo(index);
                    }
                    PendingAnalysis::StaticAll => self.invalidate_static_all_targets(),
                    _ => {}
                }
            }
            return;
        }
        if self.unset_regions_confirm_required() {
            self.core.scoped.pending_unset_analysis = Some(pending);
            return;
        }
        self.dispatch_analysis(pending);
    }

    /// 未設定の割当領域について、確認が必要か（未確認の集合が残っているか）。
    fn unset_regions_confirm_required(&self) -> bool {
        let signature = self.core.model.unset_plate_assignment_regions();
        if signature.0.is_empty() && signature.1.is_empty() {
            return false;
        }
        self.core.scoped.unset_regions_ack.as_ref() != Some(&signature)
    }

    /// 確認待ちの解析を起動する。確認済みの対象集合を記録してから起動する。
    pub fn resume_pending_analysis(&mut self) {
        let Some(pending) = self.core.scoped.pending_unset_analysis.take() else {
            return;
        };
        self.core.scoped.unset_regions_ack = Some(self.core.model.unset_plate_assignment_regions());
        self.dispatch_analysis(pending);
    }

    /// 確認待ちの解析を取り消す。
    pub fn cancel_pending_analysis(&mut self) {
        self.core.scoped.pending_unset_analysis = None;
    }

    fn dispatch_analysis(&mut self, pending: PendingAnalysis) {
        match pending {
            PendingAnalysis::StaticTarget(target) => self.start_static_target_job(target),
            PendingAnalysis::StaticAll => self.start_static_all_job(),
            PendingAnalysis::Eigen(n_modes) => self.start_eigen_job(n_modes),
            PendingAnalysis::Pushover => self.start_pushover_job(),
            PendingAnalysis::TimeHistory(input) => self.start_time_history_input_job(*input),
            PendingAnalysis::LumpedMassEigen => self.start_lumped_mass_eigen_job(),
            PendingAnalysis::LumpedMassTimeHistory(input) => {
                self.start_lumped_mass_th_input_job(*input)
            }
        }
    }
}

/// 解析前チェックの不備 1 件を診断行へ展開する。
///
/// 対象が特定できる不備は対象ごとに ID を添え、上限を超えた分は 1 行にまとめる。
///
/// 重大度は `ModelIssue` の判定をそのまま引き継ぐ。解析が成立しない不備は
/// Error、解析は通るが入力の意図を確かめたい事柄は Warning になる。
fn push_issue_diagnostics(
    diags: &mut Vec<Diagnostic>,
    issue: sepika_solver::statics::analysis::precheck::ModelIssue,
) {
    use sepika_solver::statics::analysis::precheck::{IssueSeverity, IssueTargets};

    /// 対象単位の行を並べる上限。超過分は集約 1 行にまとめる。
    const MAX_ISSUE_TARGETS: usize = 100;

    let severity = match issue.severity {
        IssueSeverity::Error => DiagSeverity::Error,
        IssueSeverity::Warning => DiagSeverity::Warning,
    };
    let (n_targets, unit) = match &issue.targets {
        IssueTargets::Model => {
            diags.push(Diagnostic {
                severity,
                message: issue.message,
                target: None,
            });
            return;
        }
        IssueTargets::Members(ids) => {
            for id in ids.iter().take(MAX_ISSUE_TARGETS) {
                diags.push(Diagnostic {
                    severity,
                    message: format!("部材 #{}: {}", id.0, issue.short),
                    target: Some(DiagTarget::Member(*id)),
                });
            }
            (ids.len(), "部材")
        }
        IssueTargets::Nodes(ids) => {
            for id in ids.iter().take(MAX_ISSUE_TARGETS) {
                diags.push(Diagnostic {
                    severity,
                    message: format!("節点 #{}: {}", id.0, issue.short),
                    target: Some(DiagTarget::Node(*id)),
                });
            }
            (ids.len(), "節点")
        }
    };
    if n_targets > MAX_ISSUE_TARGETS {
        diags.push(Diagnostic {
            severity,
            message: format!(
                "…他 {} {unit}で{}",
                n_targets - MAX_ISSUE_TARGETS,
                issue.short
            ),
            target: None,
        });
    }
}

impl App {
    pub(super) fn apply_job_result(&mut self, result: JobResult) {
        match result {
            JobResult::Pushover(res) => self.apply_pushover_result(*res),
            JobResult::Modal(res) => self.apply_eigen_result(res),
            JobResult::TimeHistory(res, source) => self.apply_time_history_result(*res, *source),
            JobResult::LumpedMass(res, source, identity) => {
                self.apply_lumped_mass_result_with_identity(*res, source.map(|s| *s), identity)
            }
            JobResult::LumpedMassUnidentified(failure) => {
                self.apply_lumped_identification_failure(*failure)
            }
            JobResult::StaticCase { key, res } => self.apply_static_case_result(key, *res),
            JobResult::Combo { id, res } => self.apply_combo_result(id, res),
            JobResult::StaticAll(computed) => self.apply_static_all_result(computed),
        }
    }
}
