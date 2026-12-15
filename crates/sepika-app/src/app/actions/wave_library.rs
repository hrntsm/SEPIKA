//! 波形ライブラリ（`sepika_io::wave_library`）に関するアクション。
//!
//! 時刻歴応答解析の入力波形（CSV）を複数プロジェクトで使い回すため、OS 標準の
//! ユーザーデータディレクトリ配下に波形を保管する。`.ovika` には波形の実体を
//! 埋め込まず、ライブラリ内のファイル名と、実行時点のファイル内容の SHA-256
//! だけを保存する（`SavedAnalysisSettings`）。

use super::*;

impl App {
    /// 利用可能な登録波形名を返す。保存先を参照できない場合は空とする。
    pub fn wave_library_names() -> Vec<String> {
        sepika_io::wave_library::wave_library_dir()
            .and_then(|dir| sepika_io::wave_library::list_wave_library(&dir).ok())
            .unwrap_or_default()
    }

    /// 上書き確認が必要な場合だけ、未登録の入力パスを返す。
    pub fn register_wave(
        &mut self,
        path: std::path::PathBuf,
        overwrite: bool,
    ) -> Option<std::path::PathBuf> {
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_error("波形ライブラリの保存先を特定できませんでした。");
            return None;
        };
        self.register_wave_in(&dir, path, overwrite)
    }

    fn register_wave_in(
        &mut self,
        dir: &std::path::Path,
        path: std::path::PathBuf,
        overwrite: bool,
    ) -> Option<std::path::PathBuf> {
        if !overwrite
            && path.file_name().is_some_and(|name| {
                sepika_io::wave_library::wave_exists(dir, &name.to_string_lossy())
            })
        {
            return Some(path);
        }
        match sepika_io::wave_library::register_wave(dir, &path) {
            Ok(name) => self.report_notice(format!("波形ライブラリへ保存しました: {name}")),
            Err(e) => self.report_error(format!("波形ライブラリへの保存に失敗しました: {e}")),
        }
        None
    }

    /// 波形ライブラリの選択を変更する（ドロップダウン UI 用）。選択が実際に
    /// 変わった場合のみ、実行時点のハッシュ（`wave_library_selected_sha256`）を
    /// 破棄する。
    ///
    /// `wave_library_selection` を経由せず直接書き換えると、波形 A を実行した
    /// あとにドロップダウンで波形 B へ選び直しただけで、A のハッシュを持った
    /// まま B が保存できてしまう（一度も実行していない name-hash の組が
    /// `.ovika` に残り、再読込時に「内容が変わっている」という事実と異なる
    /// 通知が出る）。ハッシュは [`Self::run_time_history_from_library`] で
    /// 実行したときにだけ結び直す。
    pub fn set_wave_library_selection(&mut self, name: Option<String>) {
        if name != self.core.scoped.wave_library_selection {
            self.core.scoped.wave_library_selection = name;
            self.core.scoped.wave_library_selected_sha256 = None;
        }
    }

    /// プロジェクト読込時、保存されていた波形ライブラリの選択を復元する。
    ///
    /// - ライブラリの場所が特定できない、またはライブラリに同名のファイルが
    ///   見つからない場合は、その旨を通知して選択を解除する（実行できない
    ///   選択を残さないため）。
    /// - ファイルは見つかるが内容（SHA-256）が保存時と異なる場合は、選択は
    ///   維持したうえで通知する（ライブラリ側で上書きされている可能性がある
    ///   ことを伝える。次に実行すればハッシュは最新内容へ更新される）。
    pub(crate) fn restore_wave_library_selection(
        &mut self,
        wave_name: Option<String>,
        wave_sha256: Option<String>,
    ) {
        let Some(name) = wave_name else {
            self.core.scoped.wave_library_selection = None;
            self.core.scoped.wave_library_selected_sha256 = None;
            return;
        };
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_notice(format!(
                "波形ライブラリの場所を特定できないため、選択されていた波形「{name}」を復元できません。"
            ));
            self.core.scoped.wave_library_selection = None;
            self.core.scoped.wave_library_selected_sha256 = None;
            return;
        };
        if !sepika_io::wave_library::wave_exists(&dir, &name) {
            self.report_notice(format!(
                "波形ライブラリに「{name}」が見つかりません（削除された可能性があります）。\
                 「🌊 波形を保存…」から再登録してください。"
            ));
            self.core.scoped.wave_library_selection = None;
            self.core.scoped.wave_library_selected_sha256 = None;
            return;
        }
        self.core.scoped.wave_library_selection = Some(name.clone());
        self.core.scoped.wave_library_selected_sha256 = wave_sha256.clone();
        if let Some(saved_hash) = wave_sha256 {
            if let Ok(current_hash) = sepika_io::wave_library::wave_sha256(&dir, &name) {
                if saved_hash != current_hash {
                    self.report_notice(format!(
                        "波形「{name}」の内容が保存時から変わっています\
                         （ライブラリ側で上書きされた可能性があります）。"
                    ));
                }
            }
        }
    }

    /// 質点系用の波形ライブラリ選択を復元する（立体時刻歴とは独立）。
    pub(crate) fn restore_lumped_wave_library_selection(
        &mut self,
        wave_name: Option<String>,
        wave_sha256: Option<String>,
    ) {
        let Some(name) = wave_name else {
            self.core.scoped.lumped_wave_library_selection = None;
            self.core.scoped.lumped_wave_library_selected_sha256 = None;
            return;
        };
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_notice(format!(
                "波形ライブラリの場所を特定できないため、質点系の波形「{name}」を復元できません。"
            ));
            self.core.scoped.lumped_wave_library_selection = None;
            self.core.scoped.lumped_wave_library_selected_sha256 = None;
            return;
        };
        if !sepika_io::wave_library::wave_exists(&dir, &name) {
            self.report_notice(format!(
                "波形ライブラリに質点系の波形「{name}」が見つかりません。"
            ));
            self.core.scoped.lumped_wave_library_selection = None;
            self.core.scoped.lumped_wave_library_selected_sha256 = None;
            return;
        }
        self.core.scoped.lumped_wave_library_selection = Some(name.clone());
        self.core.scoped.lumped_wave_library_selected_sha256 = wave_sha256.clone();
        if let Some(saved_hash) = wave_sha256 {
            if let Ok(current_hash) = sepika_io::wave_library::wave_sha256(&dir, &name) {
                if saved_hash != current_hash {
                    self.report_notice(format!(
                        "質点系の波形「{name}」の内容が保存時から変わっています。"
                    ));
                }
            }
        }
    }

    pub(super) fn read_wave_file(&mut self, path: &std::path::Path) -> Option<String> {
        match std::fs::read_to_string(path) {
            Ok(content) => Some(content),
            Err(e) => {
                self.report_error(format!("波形読込エラー: {e}"));
                None
            }
        }
    }

    /// 波形 CSV の内容から `GroundMotion` を組み立てる。失敗は利用者へ通知して `None`。
    ///
    /// 解析設定を引数で受けるのは、質点系が `th_dt`・`th_dir` を質点系側の値
    /// （`lumped_th_dt`・`lumped_dir`）へ差し替えた写しを渡すためである。
    pub fn ground_motion_or_report(
        &mut self,
        cfg: &crate::app::AnalysisSettings,
        content: &str,
    ) -> Option<sepika_solver::dynamic::timehistory::GroundMotion> {
        match sepika_job::wave_csv::ground_motion_from_wave_content(cfg, content) {
            Ok(w) => Some(w),
            Err(e) => {
                self.report_error(e);
                None
            }
        }
    }

    /// 「▶ 選択した波形で実行」: 波形ライブラリで選択中のファイルを読み込み、
    /// 時刻歴応答解析をジョブ実行する。実行時点のファイル内容の SHA-256 を
    /// `wave_library_selected_sha256` へ記録する（保存時にこれも同梱され、
    /// 次回読込時の内容検証に使われる）。
    pub fn run_time_history_from_library(&mut self) {
        if self.core.scoped.wave_library_selection.is_none() {
            return;
        }
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_error("波形ライブラリの保存先を特定できませんでした。".to_string());
            return;
        };
        self.run_time_history_from_library_in(&dir);
    }

    pub fn run_time_history_from_library_in(&mut self, dir: &std::path::Path) {
        let Some(name) = self.core.scoped.wave_library_selection.clone() else {
            return;
        };
        self.request_wave_file(&dir.join(&name), name, Some(dir));
    }

    /// 外部波形を読み込んで解析を要求する。登録波形の選択と照合情報は変更しない。
    pub fn run_time_history_from_csv_path(&mut self, path: &std::path::Path) {
        let name = path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        self.request_wave_file(path, name, None);
    }

    fn request_wave_file(
        &mut self,
        path: &std::path::Path,
        name: String,
        library: Option<&std::path::Path>,
    ) {
        let Some(content) = self.read_wave_file(path) else {
            return;
        };
        let cfg = self.core.analysis_cfg;
        let Some(wave) = self.ground_motion_or_report(&cfg, &content) else {
            return;
        };
        if let Some(dir) = library {
            self.core.scoped.wave_library_selected_sha256 =
                sepika_io::wave_library::wave_sha256(dir, &name).ok();
        }
        let input = self.time_history_input(wave, name);
        self.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)));
    }
}

#[test]
fn wave_registration_waits_for_overwrite_confirmation() {
    let root = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
    let library = root.join("library");
    std::fs::create_dir(&root).unwrap();
    let source = root.join("wave.csv");
    let saved = library.join("wave.csv");
    let mut app = App::default();
    std::fs::write(&source, "first").unwrap();
    assert_eq!(app.register_wave_in(&library, source.clone(), false), None);
    std::fs::write(&source, "new").unwrap();
    let pending = app.register_wave_in(&library, source.clone(), false);
    assert_eq!(pending.as_ref(), Some(&source));
    assert_eq!(std::fs::read_to_string(&saved).unwrap(), "first");
    assert_eq!(app.register_wave_in(&library, pending.unwrap(), true), None);
    assert_eq!(std::fs::read_to_string(&saved).unwrap(), "new");
    std::fs::remove_dir_all(root).unwrap();
}
