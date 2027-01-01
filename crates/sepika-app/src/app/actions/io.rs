//! プロジェクトの入出力とモデル読み込み。

use super::*;

/// 保存確認を出す解析結果サイズの閾値 [byte]。直列化した解析結果（時刻歴の
/// 詳細記録を含む）がこれを超える場合、詳細記録を保存に含めるかを確認する。
/// 読込側の上限（`sepika_io::ovika`、4 GiB）より十分小さい値とする。
pub(crate) const SAVE_RECORDING_CONFIRM_BYTES: usize = 512 * 1024 * 1024;

/// 保存前の確認ダイアログが必要か（解析結果の直列化サイズが閾値超過、かつ
/// 時刻歴の詳細記録を含む場合のみ）。
pub(crate) fn needs_recording_confirm(results_bytes: usize, has_recording: bool) -> bool {
    has_recording && results_bytes > SAVE_RECORDING_CONFIRM_BYTES
}

enum Destination<'a> {
    File(std::path::PathBuf),
    Buffer(&'a mut Vec<u8>),
}

impl App {
    /// 同じ物件を開いている間の入力と確定計算記録の変更を識別する。表示だけの操作は含まない。
    pub fn save_revision(&self) -> (u64, u64) {
        (self.input_generation(), self.core.scoped.recorded_revision)
    }

    pub fn recent_projects() -> std::io::Result<Vec<std::path::PathBuf>> {
        sepika_io::preferences::recent_projects()
    }

    pub fn remember_project(path: &std::path::Path) -> std::io::Result<()> {
        sepika_io::preferences::remember_project(path)
    }

    pub fn load_desktop_workspace<T: serde::de::DeserializeOwned>(
        project: &std::path::Path,
    ) -> Option<T> {
        sepika_io::preferences::load_desktop(project)
    }
    pub fn save_desktop_workspace<T: serde::Serialize>(
        project: &std::path::Path,
        workspace: &T,
    ) -> std::io::Result<()> {
        sepika_io::preferences::save_desktop(project, workspace)
    }
    pub fn user_materials() -> std::io::Result<Vec<sepika_core::model::Material>> {
        sepika_io::preferences::user_materials()
    }
    pub fn save_user_material(
        value: &sepika_core::model::Material,
    ) -> std::io::Result<Vec<sepika_core::model::Material>> {
        sepika_io::preferences::update_user_materials(|values| {
            if values.iter().any(|v| v.name == value.name) {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::AlreadyExists,
                    "同名のユーザー標準があります",
                ));
            }
            values.push(value.clone());
            Ok(())
        })
    }

    /// 利用者の配置設定を読み込む。形式が不正なら通知して既定の配置を維持する。
    pub fn load_workspace_preferences<T: serde::de::DeserializeOwned>(&mut self) -> Option<T> {
        match sepika_io::preferences::load() {
            Ok(value) => value,
            Err(error) => {
                self.report_notice(format!("配置設定を読み込めません: {error}"));
                None
            }
        }
    }

    /// 配置設定の変更を保存する。書き込みに失敗したら通知する。
    pub fn save_workspace_preferences<T: serde::Serialize>(
        &mut self,
        value: &T,
        previous: &mut Vec<u8>,
    ) {
        if let Err(error) = sepika_io::preferences::save(value, previous) {
            self.report_notice(format!("配置設定を保存できません: {error}"));
        }
    }

    /// 表示中のレポートを UTF-8 の CSV として保存し、失敗はログに記録する。
    pub fn save_report_csv(&mut self, path: &std::path::Path, csv: &str) {
        self.save_report(path, csv);
    }
    pub fn save_report(&mut self, path: &std::path::Path, text: &str) {
        if let Err(error) = std::fs::write(path, text) {
            self.report_error(format!("レポート保存エラー: {error}"));
        }
    }

    /// モデルを差し替え、選択・入力ドラフト・表示参照・再生位置を破棄する。配置・視点は保持する。
    /// 構造参照・断面用途などに不備があれば差し替え前に通知し、`false` を返す。
    pub fn load_model(&mut self, model: sepika_core::model::Model) -> bool {
        if let Err(error) = model.validate_reference_ids() {
            self.report_error(format!("読込モデルの検証エラー: {error}"));
            return false;
        }
        if let Err(error) = model.validate_frame_node_counts() {
            self.report_error(format!("読込モデルの検証エラー: {error}"));
            return false;
        }
        if let Err(error) = model.validate_wall_primary_materials() {
            self.report_error(format!("読込モデルの検証エラー: {error}"));
            return false;
        }
        if let Err(error) = model.validate_section_uses() {
            self.report_error(format!("読込モデルの検証エラー: {error}"));
            return false;
        }
        self.core.model = model;
        self.core.analysis_cfg.steel_route_two = false;
        self.core.analysis_cfg.column_beam = Default::default();
        self.core.analysis_cfg.steel_compression_method = Default::default();
        self.core.scoped = ModelScoped::default();
        self.notify(Change::ModelLoaded);
        true
    }

    /// プロジェクトを指定パスへ保存し、成功時に保存先と未保存フラグを更新する。詳細記録の確認条件は [`Self::save_project_to_opts`] に従う。
    /// 架構応力不要の直接検定は生成入力・検定版が有効なら解析が古い・未実行でも単独保存できるが、古い自動部材荷重が材長を外れる場合や質量設定が未準備の場合は成果を除外する。
    /// 振動荷重ケースは解析結果を同梱する場合に保存する。
    pub fn save_project_to(&mut self, path: std::path::PathBuf) {
        self.save_project_to_opts(path, None);
    }

    /// [`Self::save_project_to`] と同じ条件で保存し、`include_recording` で時刻歴詳細記録の同梱を指定する。
    /// `None` は詳細記録を含む解析結果が `SAVE_RECORDING_CONFIRM_BYTES` を超える場合に保存を確認待ちとする。
    /// `Some(true)` は詳細記録を含め、`Some(false)` は除外する。メモリ上の記録は保持する。
    pub fn save_project_to_opts(
        &mut self,
        path: std::path::PathBuf,
        include_recording: Option<bool>,
    ) {
        self.save_into(Destination::File(path), include_recording)
    }
    /// 入力と保存可能な記録をまとめる。編集中の保存先と変更状態は維持する。
    pub fn ovika_bytes(&mut self) -> Result<Vec<u8>, String> {
        let mut out = Vec::new();
        self.save_into(Destination::Buffer(&mut out), Some(true));
        if let Some(e) = self.core.scoped.last_error.take() {
            return Err(e);
        }
        if out.is_empty() {
            return Err("保存データを作成できません".into());
        }
        Ok(out)
    }
    /// 現在の物件を model.ovika として添付用 ZIP に格納する。内容は匿名化しない。
    pub fn ovika_attachment(&mut self) -> Result<Vec<u8>, String> {
        let bytes = self.ovika_bytes()?;
        sepika_io::report::report_archive(&[("model.ovika", bytes)]).map_err(|e| e.to_string())
    }

    fn save_into(&mut self, destination: Destination<'_>, include_recording: Option<bool>) {
        self.core.scoped.last_error = None;
        if let Err(error) = self.core.model.validate_reference_ids() {
            self.report_error(format!("保存エラー: {error}"));
            return;
        }
        let discard_auto_loads = self.core.scoped.staleness.preparation_stale
            && self.core.model.load_cases.iter().any(|case| {
                case.member.iter().any(|load| {
                    load.source.is_auto()
                        && self.core.model.element(load.elem).is_some_and(|element| {
                            load.validate_extent(self.core.model.member_length(element))
                                .is_err()
                        })
                })
            });
        let pending_mass_method = self.core.model.mass_method != self.core.analysis_cfg.mass_method;
        let prep = self
            .core
            .scoped
            .preparation
            .as_ref()
            .filter(|_| !self.core.scoped.staleness.preparation_stale && !pending_mass_method)
            .map(rmp_serde::to_vec_named);
        let exclude_recording = include_recording == Some(false);
        let taken_recordings = if exclude_recording {
            self.core
                .scoped
                .results
                .as_mut()
                .map(|bundle| bundle.take_th_recordings())
        } else {
            None
        };
        let valid_design = self.require_design_input().is_ok();
        let persist_results = !discard_auto_loads
            && !pending_mass_method
            && self.core.scoped.results.is_some()
            && (!self.core.scoped.staleness.results_stale
                || self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .is_some_and(|b| b.lumped_identification_failure.is_some())
                || (valid_design
                    && self
                        .core
                        .scoped
                        .results
                        .as_ref()
                        .is_some_and(|b| b.design_source().is_none())));
        let results = self
            .core
            .scoped
            .results
            .as_ref()
            .filter(|_| persist_results)
            .map(|bundle| SavedResults {
                bundle: {
                    let mut saved = if self.core.scoped.staleness.results_stale {
                        std::borrow::Cow::Owned(ResultsBundle {
                            lumped_identification_failure: bundle
                                .lumped_identification_failure
                                .clone(),
                            analysis_contract_version: bundle.analysis_contract_version,
                            reference_sources: bundle
                                .reference_sources
                                .iter()
                                .filter(|(key, _)| *key == ResultInputKey::Design)
                                .cloned()
                                .collect(),
                            reference_runs: bundle
                                .reference_runs
                                .iter()
                                .filter(|(key, _)| *key == ResultInputKey::Design)
                                .cloned()
                                .collect(),
                            unassigned: bundle.unassigned.clone(),
                            calculation_records:
                                crate::app::calculation_records::CalculationRecords {
                                    design: bundle.calculation_records.design.clone(),
                                    ..Default::default()
                                },
                            beam_checks: bundle.beam_checks.clone(),
                            slab_checks: bundle.slab_checks.clone(),
                            design_contract_version: bundle.design_contract_version,
                            input_records: bundle
                                .input_records
                                .iter()
                                .filter(|(key, _)| *key == ResultInputKey::Design)
                                .cloned()
                                .collect(),
                            ..Default::default()
                        })
                    } else {
                        std::borrow::Cow::Borrowed(bundle)
                    };
                    if !valid_design
                        && (saved.has_design_results()
                            || saved.design_contract_version.is_some()
                            || saved
                                .input_records
                                .iter()
                                .any(|(key, _)| *key == ResultInputKey::Design))
                    {
                        saved.to_mut().clear_design_results();
                    }
                    self.filter_vibration_results(&mut saved);
                    if (saved.lumped.is_some() || saved.lumped_input_identity.is_some())
                        && !self.lumped_window_is_current()
                    {
                        let saved = saved.to_mut();
                        saved.lumped = None;
                        saved.lumped_input_identity = None;
                    }
                    saved
                },
                last_static: self.core.scoped.last_static,
                pushover_view_dir: Some(self.core.scoped.pushover_view_dir),
                view_vibration_case: self.core.scoped.view_vibration_case,
                view_lumped_vibration_case: self.core.scoped.view_lumped_vibration_case,
                last_run: self.core.scoped.staleness.last_run,
            })
            .as_ref()
            .map(rmp_serde::to_vec_named);
        if let Some(taken) = taken_recordings {
            if let Some(bundle) = self.core.scoped.results.as_mut() {
                bundle.restore_th_recordings(taken);
            }
        }
        let analysis_settings = Some(rmp_serde::to_vec_named(&SavedAnalysisSettings {
            references: Some(self.saved_references()),
            design_settings: Some(DesignSettings::capture(&self.core)),
            cfg: self.core.analysis_cfg,
            wave_name: self.core.scoped.wave_library_selection.clone(),
            wave_sha256: self.core.scoped.wave_library_selected_sha256.clone(),
            lumped_wave_name: self.core.scoped.lumped_wave_library_selection.clone(),
            lumped_wave_sha256: self.core.scoped.lumped_wave_library_selected_sha256.clone(),
        }));
        let prep_bytes = self.encoded_or_notice(prep, "準備計算の結果");
        let results_bytes = self.encoded_or_notice(results, "解析結果");
        let analysis_settings_bytes = self.encoded_or_notice(analysis_settings, "解析設定");

        if let (Destination::File(path), None) = (&destination, include_recording) {
            let has_recording = self
                .core
                .scoped
                .results
                .as_ref()
                .filter(|_| persist_results)
                .is_some_and(|b| b.has_th_recording());
            let size = results_bytes.as_ref().map(|b| b.len()).unwrap_or(0);
            if needs_recording_confirm(size, has_recording) {
                self.core.scoped.pending_save_recording =
                    Some((path.clone(), size as u64 / (1024 * 1024)));
                return;
            }
        }

        let diagnostics = self.archive_diagnostics();
        let diagnostic_bytes =
            self.encoded_or_notice(Some(rmp_serde::to_vec_named(&diagnostics)), "診断");
        let extras = sepika_io::ovika::OvikaExtras {
            preparation: prep_bytes.as_deref(),
            results: results_bytes.as_deref(),
            analysis_settings: analysis_settings_bytes.as_deref(),
        };
        let report_bytes = match rmp_serde::to_vec_named(self.calculation_report_info()) {
            Ok(bytes) => bytes,
            Err(e) => {
                self.report_error(format!("計算書情報を保存できません　{e}"));
                return;
            }
        };
        let taken_vibration_cases = if persist_results {
            None
        } else {
            Some((
                std::mem::take(&mut self.core.model.vibration_cases),
                std::mem::take(&mut self.core.model.lumped_vibration_cases),
            ))
        };
        let save_model = (discard_auto_loads || pending_mass_method).then(|| {
            let mut model = self.core.model.clone();
            model.mass_method = self.core.analysis_cfg.mass_method;
            if discard_auto_loads {
                for case in &mut model.load_cases {
                    case.nodal.retain(|load| !load.source.is_auto());
                    case.member.retain(|load| !load.source.is_auto());
                }
            }
            model
        });
        let target = save_model.as_ref().unwrap_or(&self.core.model);
        let archive = diagnostic_bytes.as_deref();
        let save_result = match destination {
            Destination::Buffer(out) => sepika_io::ovika::write_ovika(
                || Ok(std::io::Cursor::new(out)),
                target,
                extras,
                archive,
                Some(&report_bytes),
            )
            .map(|_| None),
            Destination::File(path) => sepika_io::ovika::save_ovika_with_records(
                &path,
                target,
                extras,
                archive,
                Some(&report_bytes),
            )
            .map(|_| Some(path)),
        };
        if let Some((spatial, lumped)) = taken_vibration_cases {
            self.core.model.vibration_cases = spatial;
            self.core.model.lumped_vibration_cases = lumped;
        }
        if matches!(save_result, Ok(Some(_))) && diagnostic_bytes.is_some() {
            self.core.scoped.saved_diagnostics = diagnostics.sections;
            self.core.scoped.diagnostic_revision += 1;
        }
        match save_result {
            Ok(None) => {}
            Ok(Some(path)) => {
                let name = path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_else(|| path.display().to_string());
                self.report_notice(format!("保存しました: {}", name));
                self.core.scoped.project_path = Some(path);
                self.core.scoped.staleness.unsaved_changes = false;
            }
            Err(e) => self.report_error(format!("保存エラー: {}", e)),
        }
    }

    /// 時刻歴詳細記録を除外して保存する。メモリ上の記録は保持する。
    pub fn save_project_without_recording(&mut self, path: std::path::PathBuf) {
        self.save_project_to_opts(path, Some(false));
    }

    /// 保存サイズの確認待ちを解消する。`None` は保存せず取り消す。
    pub fn resolve_pending_save_recording(&mut self, include: Option<bool>) {
        if let Some((path, _)) = self.core.scoped.pending_save_recording.take() {
            if let Some(include) = include {
                self.save_project_to_opts(path, Some(include));
            }
        }
    }

    /// 保存用の派生データの直列化結果を受け取り、失敗していれば注意を報告する。
    ///
    /// 準備計算・解析結果はいずれもモデルから再計算できる派生データなので、
    /// 直列化に失敗しても保存自体は続行する（モデルは保存し、注意を報告する）。
    fn encoded_or_notice(
        &mut self,
        encoded: Option<Result<Vec<u8>, rmp_serde::encode::Error>>,
        label: &str,
    ) -> Option<Vec<u8>> {
        match encoded {
            Some(Ok(bytes)) => Some(bytes),
            Some(Err(e)) => {
                self.report_notice(format!(
                    "{}を保存できませんでした（モデルは保存します）: {}",
                    label, e
                ));
                None
            }
            None => None,
        }
    }

    /// プロジェクトを指定パスから読み込む。成功時はモデルを差し替える。
    ///
    /// 準備計算の結果・解析結果・解析設定が同梱されていれば復元し、
    /// 実行済み扱いにする。ただし現在の標準パネル適用条件を満たさない旧成功成果は、
    /// 共通理由の未算定記録を確認して利用不可にする。準備計算・解析結果は、同梱がない・復号に失敗した場合は
    /// 未実行のままとし、解析または準備計算の実行時に再計算する。
    /// 解析設定は同梱がない・復号に失敗した場合はモデル差し替え直後の値を用いる。ただし質量モデルの方式
    /// （`mass_method`）だけは、解析設定の同梱有無によらず、読み込んだ
    /// モデル側の値へ必ず同期する（単一情報源の原則。詳細は本体側のコメント参照）。
    pub fn open_project_from(&mut self, path: std::path::PathBuf) {
        let contents = sepika_io::ovika::load_ovika(&path);
        self.open_contents(path, contents)
    }
    pub fn open_ovika_bytes(&mut self, path: std::path::PathBuf, data: &[u8]) {
        self.open_contents(
            path,
            sepika_io::ovika::read_ovika(std::io::Cursor::new(data)),
        )
    }
    fn open_contents(
        &mut self,
        path: std::path::PathBuf,
        contents: Result<sepika_io::ovika::OvikaContents, impl std::fmt::Display>,
    ) {
        self.core.scoped.last_error = None;
        match contents {
            Ok(contents) => {
                if let Err(e) = contents.model.validate_for_project_load() {
                    self.report_error(format!("読込モデルの検証エラー: {:?}", e));
                    return;
                }
                let info = contents
                    .report_info
                    .as_deref()
                    .map(rmp_serde::from_slice::<ReportInfo>)
                    .transpose()
                    .map_err(|e| e.to_string())
                    .and_then(|info| {
                        let info = info.unwrap_or_default();
                        info.validate()?;
                        Ok(info)
                    });
                let info = match info {
                    Ok(info) => info,
                    Err(e) => {
                        self.report_error(format!("計算書情報を読み込めません　{e}"));
                        return;
                    }
                };
                if !self.load_model(contents.model) {
                    return;
                }
                self.core.scoped.report_info = info;
                if let Some(saved) = self
                    .decode_on_load::<SavedAnalysisSettings>(contents.analysis_settings, "解析設定")
                {
                    if let Some(settings) = saved.design_settings {
                        settings.apply(&mut self.core);
                    }
                    self.core.analysis_cfg = saved.cfg;
                    self.core.analysis_cfg.mass_method = self.core.model.mass_method;
                    self.restore_references(saved.references);
                    self.restore_wave_library_selection(saved.wave_name, saved.wave_sha256);
                    self.restore_lumped_wave_library_selection(
                        saved.lumped_wave_name,
                        saved.lumped_wave_sha256,
                    );
                }
                self.core.analysis_cfg.mass_method = self.core.model.mass_method;
                let mut weight_preparation_required = false;
                if let Some(prep) =
                    self.decode_on_load::<PreparationResult>(contents.preparation, "準備計算の結果")
                {
                    if !prep.is_current_contract() {
                        self.report_notice("保存された準備計算の計算契約版が異なります。準備計算を再実行してください。");
                    } else if sepika_job::weight_preparation::require_current_generated_mass(
                        &self.core.model,
                    )
                    .is_err()
                    {
                        weight_preparation_required = true;
                    } else {
                        self.core.scoped.preparation = Some(prep);
                        self.core.scoped.staleness.preparation_stale = false;
                        self.core.scoped.preparation_diagnostics = Some(self.preparation_section());
                    }
                }
                if let Some(saved) =
                    self.decode_on_load::<SavedResults>(contents.results, "解析結果")
                {
                    let bundle = saved.bundle;
                    self.core.scoped.pushover_view_dir =
                        saved.pushover_view_dir.unwrap_or_else(|| {
                            match (bundle.pushover_x.is_some(), bundle.pushover_y.is_some()) {
                                (true, false) => SeismicDir::X,
                                (false, true) => SeismicDir::Y,
                                _ => self.core.analysis_cfg.push_dir,
                            }
                        });
                    self.core.scoped.results = Some(bundle);
                    self.core.scoped.last_static = saved.last_static;
                    self.core.scoped.staleness.last_run = saved.last_run;
                    self.validate_restored_results();
                    let mut bundle =
                        std::borrow::Cow::Owned(self.core.scoped.results.take().unwrap());
                    self.core.scoped.view_vibration_case = saved.view_vibration_case;
                    self.core.scoped.view_lumped_vibration_case = saved.view_lumped_vibration_case;
                    let rejected = self.filter_vibration_results(&mut bundle);
                    if rejected {
                        self.report_notice("保存時刻歴の入力識別が欠落または不一致のため、該当結果を復元しませんでした。時刻歴解析を再実行してください。");
                    }
                    self.core.scoped.results = Some(bundle.into_owned());
                    let bundle = self.core.scoped.results.as_ref().unwrap();
                    let only_historical_vibration = (!bundle.time_histories.is_empty()
                        || !bundle.lumped_results.is_empty())
                        && !bundle.input_records.iter().any(|(key, _)| {
                            *key != ResultInputKey::Design
                                && self.require_result_input(key.clone()).is_ok()
                        });
                    if !bundle.has_analysis_results() || only_historical_vibration {
                        self.core.scoped.staleness.results_stale = true;
                        self.core.scoped.staleness.last_run = None;
                    }
                    self.hydrate_saved_vibration_views(
                        saved.view_vibration_case,
                        saved.view_lumped_vibration_case,
                    );
                }
                self.prune_orphan_vibration_cases();
                if let Some(archive) = self
                    .decode_on_load::<crate::app::diagnostics::archive::Archive>(
                        contents.diagnostics,
                        "診断",
                    )
                {
                    self.restore_diagnostics(archive);
                }
                self.core.scoped.project_path = Some(path);
                if weight_preparation_required {
                    self.report_notice("保存された地震用重量の生成記録が現在の入力または重量と一致しません。準備計算を再実行してください。");
                }
            }
            Err(e) => self.report_error(format!("読込エラー: {}", e)),
        }
    }

    /// 読み込んだ派生データを復号する。失敗しても読込自体は続行し、
    /// 未復元（再計算が必要）である旨を注意として報告する。
    fn decode_on_load<T: serde::de::DeserializeOwned>(
        &mut self,
        bytes: Option<Vec<u8>>,
        label: &str,
    ) -> Option<T> {
        let bytes = bytes?;
        match rmp_serde::from_slice::<T>(&bytes) {
            Ok(value) => Some(value),
            Err(e) => {
                self.report_notice(format!(
                    "保存された{}を読み込めませんでした（再実行が必要です）: {}",
                    label, e
                ));
                None
            }
        }
    }
}
