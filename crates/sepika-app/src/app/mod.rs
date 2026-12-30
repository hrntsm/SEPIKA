pub mod calculation;

mod check_positions;
mod combination;
pub mod design_batch;
pub mod frame_review;
pub mod ratio_preview;
pub use design_batch::{CheckScope, CheckStatus, DesignCheck, FrameChecks};
mod input_records;
pub use check_positions::CheckPositionLabels;
pub use combination::{combination_label, StaticCases, StoredCombination};
pub use input_records::{same_loaded_shape, InputRecords};
use std::time::SystemTime;

use sepika_core::ids::{
    ElemId, LoadCaseId, LumpedVibrationCaseId, MaterialId, NodeId, SectionId, VibrationCaseId,
};
use sepika_design_jp::LoadTerm;
use sepika_edit::UndoStack;
use sepika_solver::statics::analysis::{AiMode, SeismicDir};

use sepika_job::preparation_result::PreparationResult;
use sepika_job::settings::{AnalysisSettings, SoilClass, ThDir};

/// 静的解析結果の格納キー。ユーザー荷重ケースと地震静的(Ai)を型で区別し、
/// LoadCaseId(0) の二重使用(ユーザーケース0と地震結果の同居)を解消する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StaticCaseKey {
    /// ユーザー定義の荷重ケース
    User(LoadCaseId),
    /// 地震静的(Ai 分布)。方向別に共存できる
    Seismic(SeismicDir),
}

/// 静的解析の実行対象（「単体実行」で選ぶ対象）。
///
/// 荷重ケース単体と荷重組合せは、いずれも同じ導線（単体実行／一括解析）から
/// 実行する。組合せの求解は荷重ケース単体の解析結果の線形和として行うため
/// （`Analysis::linear_combination`）、両者は「解析の実行対象」として同列に扱える。
///
/// `Combo` のインデックスは **`Model::combinations` 上の位置**
/// （結果側の位置を指す [`StaticKey::Combo`] とは別）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StaticTarget {
    Case(LoadCaseId),
    Combo(usize),
}

/// 未設定の割当領域の確認待ちになっている解析実行。利用者が続行を選んだら
/// `App::resume_pending_analysis` が同じ解析を起動し直す。
pub enum PendingAnalysis {
    /// 静的解析の単体実行（荷重ケースまたは荷重組合せ）。
    StaticTarget(StaticTarget),
    /// 静的解析の一括解析。
    StaticAll,
    /// 固有値解析（モード数）。
    Eigen(usize),
    /// 増分解析。
    Pushover,
    /// 時刻歴応答解析（入力波）。
    TimeHistory(Box<TimeHistoryInput<sepika_solver::dynamic::timehistory::GroundMotion>>),
    /// 質点系固有値。
    LumpedMassEigen,
    /// 質点系時刻歴（入力加速度列）。
    LumpedMassTimeHistory(Box<TimeHistoryInput<Vec<f64>>>),
}

/// 生成済み波形と、その生成・実行条件。
pub struct TimeHistoryInput<T> {
    pub data: T,
    pub source: TimeHistorySource,
}

/// 時刻歴成果の入力識別と開始時の対象ケース。
#[derive(Clone)]
pub struct TimeHistorySource {
    pub(crate) raw_identity: String,
    pub cfg: AnalysisSettings,
    pub wave_name: String,
    pub identity: String,
    pub(crate) analysis_identity: String,
    pub(crate) dependency_identity: Option<String>,
    pub target: Option<u32>,
}

/// 表示対象の静的解析結果を指すキー。荷重ケース単体（ユーザー／地震静的）か
/// 荷重組合せかを区別する。
///
/// `Case` は `StaticCaseKey` をそのままネストする形を採る（`User`/`Seismic`/`Combo`
/// にフラット化する案もあったが、`current_static` やナビゲータでの
/// `bundle.statics` 引き当ては User/Seismic を区別する必要がなく
/// `StaticCaseKey` の等値比較 1 本で完結するため、ネストの方が呼び出し側の
/// 分岐が増えずシンプルに書ける）。
///
/// `Combo` のインデックスは **`ResultsBundle.combos` 上の位置**
/// （`model.combinations` のインデックスではない）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StaticKey {
    Case(StaticCaseKey),
    Combo(usize),
}

/// stale（要再計算）状態。
#[derive(Clone, Debug)]
pub struct Staleness {
    pub results_stale: bool,
    pub design_stale: bool,
    pub last_run: Option<SystemTime>,
    /// ファイル保存後に編集があったか（タイトル/ステータスの未保存マーカー用）。
    /// `mark_fresh`（解析完了）ではクリアされず、保存/読込時のみクリアする。
    pub unsaved_changes: bool,
    /// 診断（モデル整合性チェック）が未実行または編集後で古いか。
    /// `Default` では「まだ一度も実行していない」ことを表すため true とする
    /// （他フィールドと異なり、モデル新規作成・読込直後にも診断タブを開いた
    /// 時点で必ず一度実行させたいため）。
    pub diagnostics_stale: bool,
    /// 準備計算（剛域・荷重同期・Ai 分布の確定）が未実行または編集後で古いか。
    /// `diagnostics_stale` と同じ理由で `Default` は true（未実行）とする。
    /// 解析の実行前に `ensure_preparation` が参照する。
    pub preparation_stale: bool,
    pub frame_preparation_stale: bool,
}

impl Default for Staleness {
    fn default() -> Self {
        Self {
            results_stale: false,
            design_stale: false,
            last_run: None,
            unsaved_changes: false,
            diagnostics_stale: true,
            preparation_stale: true,
            frame_preparation_stale: true,
        }
    }
}

impl Staleness {
    /// モデル/荷重が編集された → 下流を stale にする。
    pub fn mark_edited(&mut self) {
        self.results_stale = true;
        self.design_stale = true;
        self.unsaved_changes = true;
        self.diagnostics_stale = true;
        self.preparation_stale = true;
        self.frame_preparation_stale = true;
    }
    /// 計算に用いないモデルデータ（通り芯）が編集された → 未保存フラグだけ立てる。
    ///
    /// 通り芯は識別のための呼称であり、応力・断面算定・保有耐力のいずれにも入らない。
    /// [`Staleness::mark_edited`] を使うと通り芯を 1 本足しただけで解析結果・設計結果・
    /// 準備計算が陳腐化してしまうため、保存が必要なことだけを記録する。
    pub fn mark_non_calc_edited(&mut self) {
        self.unsaved_changes = true;
    }

    /// 解析が完了 → 最新化する。
    /// 解析の成功は、再計算していない検定を認定しない。
    pub fn mark_fresh(&mut self) {
        self.results_stale = false;
        self.last_run = Some(sepika_job::record_time());
    }
}

pub use sepika_core::diagnostic::{DiagSeverity, DiagTarget, Diagnostic};

use sepika_design_jp::floor::{BeamCheck, SlabCheck};

pub use sepika_design_jp::design_batch::{group_member_checks, MemberChecks};
use sepika_design_jp::joint_wiring::JointCheck;
#[cfg(test)]
use sepika_design_jp::steel_route_two::PositionCheck;

/// プロジェクトファイル（.ovika）へ保存する解析結果一式。
///
/// 結果本体（[`ResultsBundle`]）に加えて、復元後に結果タブ・設計タブが
/// 保存時と同じ表示になるよう表示状態（`last_static`）と最終実行時刻も持つ。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SavedResults<B = ResultsBundle> {
    pub bundle: B,
    /// 表示対象の静的解析結果。
    pub last_static: Option<StaticKey>,
    /// 表示中の増分解析方向。欠落時は保持方向と解析設定から選択する。
    #[serde(default)]
    pub pushover_view_dir: Option<SeismicDir>,
    /// 表示中の立体時刻歴振動ケース。
    #[serde(default)]
    pub view_vibration_case: Option<VibrationCaseId>,
    /// 表示中の質点系振動ケース。
    #[serde(default)]
    pub view_lumped_vibration_case: Option<LumpedVibrationCaseId>,
    /// 解析の最終実行時刻。
    pub last_run: Option<SystemTime>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DesignSettings {
    #[serde(default)]
    rc_bond_records: result_validity::RcBondRecords,
    pub design_term: LoadTerm,
    pub design_frame: sepika_design_jp::secondary::holding_capacity::FrameType,
    pub design_rank: sepika_design_jp::secondary::holding_capacity::MemberRank,
    pub design_rank_auto: bool,
    pub wall_structure: bool,
    pub ultimate_include_bond: bool,
    pub ultimate_upper_factor: f64,
    pub ultimate_biaxial_shear: bool,
    pub ultimate_biaxial_bending: bool,
    pub ultimate_use_pushover: bool,
}
impl DesignSettings {
    pub fn capture(core: &AppCore) -> Self {
        Self {
            rc_bond_records: core.scoped.rc_bond_records.clone(),
            design_term: core.design_term,
            design_frame: core.design_frame,
            design_rank: core.design_rank,
            design_rank_auto: core.design_rank_auto,
            wall_structure: core.wall_structure,
            ultimate_include_bond: core.ultimate_include_bond,
            ultimate_upper_factor: core.ultimate_upper_factor,
            ultimate_biaxial_shear: core.ultimate_biaxial_shear,
            ultimate_biaxial_bending: core.ultimate_biaxial_bending,
            ultimate_use_pushover: core.ultimate_use_pushover,
        }
    }
    pub(super) fn apply(&self, core: &mut AppCore) {
        core.scoped
            .rc_bond_records
            .clone_from(&self.rc_bond_records);
        core.design_term = self.design_term;
        core.design_frame = self.design_frame;
        core.design_rank = self.design_rank;
        core.design_rank_auto = self.design_rank_auto;
        core.wall_structure = self.wall_structure;
        core.ultimate_include_bond = self.ultimate_include_bond;
        core.ultimate_upper_factor = self.ultimate_upper_factor;
        core.ultimate_biaxial_shear = self.ultimate_biaxial_shear;
        core.ultimate_biaxial_bending = self.ultimate_biaxial_bending;
        core.ultimate_use_pushover = self.ultimate_use_pushover;
    }
}

/// プロジェクトファイル（.ovika）へ保存する解析タブの設定値一式。
///
/// `AnalysisSettings` は `to_job_params`・`compute_job` 等へ値渡しされる箇所が
/// 多く `Copy` に依存しているため、`String` を持つ波形ライブラリの選択状態は
/// `AnalysisSettings` 本体には加えず、この保存専用のラッパーで包む
/// （`analysis_settings.msgpack` のエントリ本体）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SavedAnalysisSettings {
    #[serde(default)]
    pub references: Option<references::ProjectReferences>,
    pub cfg: AnalysisSettings,
    #[serde(default)]
    pub design_settings: Option<DesignSettings>,
    /// 波形ライブラリ（`sepika_io::wave_library`）で選択中の波形ファイル名。
    pub wave_name: Option<String>,
    /// `wave_name` を実行／保存した時点のライブラリ内ファイルの SHA-256。
    /// 読込側は、ライブラリ側のファイルが差し替えられていないかの検証に使う。
    pub wave_sha256: Option<String>,
    /// 質点系時刻歴の波形ライブラリ選択（立体時刻歴とは独立）。
    #[serde(default)]
    pub lumped_wave_name: Option<String>,
    #[serde(default)]
    pub lumped_wave_sha256: Option<String>,
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ResultsBundle {
    #[serde(default)]
    pub calculation_records: calculation_records::CalculationRecords,
    #[serde(default)]
    pub reference_vibration_settings: Vec<(result_validity::ResultInputKey, AnalysisSettings)>,
    #[serde(default)]
    pub reference_runs: Vec<(result_validity::ResultInputKey, String)>,
    #[serde(default)]
    pub reference_sources: Vec<(result_validity::ResultInputKey, references::InputReference)>,
    #[serde(default)]
    pub holding_evaluations: Vec<result_validity::HoldingEvaluationInput>,
    pub statics: StaticCases,
    /// 表示・検定対象の組合せ名と構成ケース。
    pub combos: Vec<(String, StoredCombination)>,
    pub modal: Option<sepika_solver::dynamic::eigen::ModalResult>,
    /// 再検定の範囲。表示対象の変更や検定結果の破棄で変更しない。
    #[serde(default)]
    pub check_all_combinations: bool,
    #[serde(default)]
    pub unassigned: FrameChecks,
    /// 個別検定は1行。一括検定は失敗・表示専用を含む登録順。
    #[serde(default)]
    pub design_rows: Vec<DesignCheck>,
    /// 検定詳細に表示する組合せの登録位置。
    #[serde(default)]
    pub detail_index: Option<usize>,
    /// 床の中での小梁設計（単純梁・片持ち梁）。
    pub beam_checks: Vec<BeamCheck>,
    /// スラブ（床）の設計（一方向曲げ）。
    pub slab_checks: Vec<SlabCheck>,
    /// X 方向の増分解析結果。
    #[serde(default)]
    pub pushover_x: Option<sepika_solver::nonlinear::pushover::PushoverResult>,
    /// Y 方向の増分解析結果。
    #[serde(default)]
    pub pushover_y: Option<sepika_solver::nonlinear::pushover::PushoverResult>,
    pub time_history: Option<sepika_solver::dynamic::timehistory::ResponseResult>,
    /// 立体時刻歴結果（振動ケース ID 別）。
    #[serde(default)]
    pub time_histories: Vec<(
        VibrationCaseId,
        sepika_solver::dynamic::timehistory::ResponseResult,
    )>,
    /// 質点系解析結果（モデル・固有値・時刻歴）。表示中の窓口。
    #[serde(default)]
    pub lumped: Option<sepika_solver::dynamic::lumped_mass::LumpedMassResult>,
    pub lumped_input_identity: Option<String>,
    pub lumped_identification_failure:
        Option<sepika_solver::dynamic::lumped_mass::LumpedMassIdentificationFailure>,
    /// 質点系結果（振動ケース ID 別）。
    #[serde(default)]
    pub lumped_results: Vec<(
        LumpedVibrationCaseId,
        sepika_solver::dynamic::lumped_mass::LumpedMassResult,
    )>,
    #[serde(default)]
    pub input_records: InputRecords,
    /// 生成時の解析契約版。欠落は版不明であり、現行版へ補完しない。
    #[serde(default)]
    pub analysis_contract_version: Option<u32>,
    /// 生成時の検定契約版。解析とは独立して完全一致を要求する。
    #[serde(default)]
    pub design_contract_version: Option<u32>,
    #[serde(default)]
    pub rc_beam_confirmations:
        std::collections::BTreeMap<ElemId, result_validity::RcBeamConfirmation>,
    #[serde(default)]
    pub rc_beam_opposite_runs: [Option<Box<sepika_solver::nonlinear::pushover::PushoverResult>>; 2],
}

impl ResultsBundle {
    /// 方向別スロットの増分解析結果を返す。
    pub fn pushover_for_dir(
        &self,
        dir: SeismicDir,
    ) -> Option<&sepika_solver::nonlinear::pushover::PushoverResult> {
        match dir {
            SeismicDir::X => self.pushover_x.as_ref(),
            SeismicDir::Y => self.pushover_y.as_ref(),
        }
    }

    /// 地震静的（EX/EY）の結果。
    pub fn seismic(&self, dir: SeismicDir) -> Option<&sepika_solver::statics::linear::StaticOnce> {
        self.statics
            .iter()
            .find(|(k, _)| *k == StaticCaseKey::Seismic(dir))
            .map(|(_, s)| s)
    }
}

use sepika_job::static_analysis::StaticAllComputed;

/// バックグラウンド解析ジョブ（増分解析／時刻歴／静的解析の単体実行・一括解析）が
/// 送る結果。
pub enum JobResult {
    Pushover(Box<Result<sepika_solver::nonlinear::pushover::PushoverResult, String>>),
    /// 固有値解析（モード数は起動時の `analysis_cfg.n_modes`）。
    Modal(Result<sepika_solver::dynamic::eigen::ModalResult, String>),
    /// 時刻歴応答解析。`ResponseResult` は詳細記録を含み大きいため Box で運ぶ。
    TimeHistory(
        Box<Result<sepika_solver::dynamic::timehistory::ResponseResult, String>>,
        Box<TimeHistorySource>,
    ),
    /// 質点系（固有値・時刻歴）。方向別ピークを含み大きいため Box で運ぶ。
    LumpedMass(
        Box<Result<sepika_solver::dynamic::lumped_mass::LumpedMassResult, String>>,
        Option<Box<TimeHistorySource>>,
        Option<String>,
    ),
    LumpedMassUnidentified(
        Box<sepika_solver::dynamic::lumped_mass::LumpedMassIdentificationFailure>,
    ),
    /// 線形静的・地震静的(Ai)（`StaticCaseKey` で結果格納先を区別）。
    StaticCase {
        key: StaticCaseKey,
        res: Box<Result<sepika_solver::statics::linear::StaticOnce, String>>,
    },
    /// 単一の荷重組合せ解析。
    Combo {
        id: sepika_core::ids::LoadCombinationId,
        res: Result<StaticAllComputed, String>,
    },
    /// 一括解析。共通の準備に失敗した場合だけ全体がエラーになる。
    StaticAll(Result<StaticAllComputed, String>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnalysisJobKind {
    LinearStatic,
    Seismic,
    Combination,
    StaticAll,
    Eigen,
    Pushover,
    TimeHistory { nonlinear: bool },
    LumpedMass { time_history: bool },
}

impl AnalysisJobKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::LinearStatic => "線形静的解析",
            Self::Seismic => "地震静的解析",
            Self::Combination => "荷重組合せ解析",
            Self::StaticAll => "一括解析",
            Self::Eigen => "固有値解析",
            Self::Pushover => "増分解析",
            Self::TimeHistory { nonlinear: false } => "時刻歴応答(線形)",
            Self::TimeHistory { nonlinear: true } => "時刻歴応答(非線形)",
            Self::LumpedMass {
                time_history: false,
            } => "質点系固有値",
            Self::LumpedMass { time_history: true } => "質点系時刻歴",
        }
    }
}

/// バックグラウンド解析ジョブ。重い解析(増分解析・時刻歴・静的解析の単体実行と
/// 一括解析)を UI スレッドから逃がす。
/// 結果は poll_job で受け取り適用する。
pub struct AnalysisJob {
    pub reference_source: references::InputReference,
    pub kind: AnalysisJobKind,
    pub started: std::time::SystemTime,
    input: Vec<u8>,
    rx: std::sync::mpsc::Receiver<JobResult>,
}

/// ログの重要度。下ドック（ログパネル）での色分けと文頭ラベルに使う。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LogLevel {
    Info,
    Notice,
    Error,
}

impl LogLevel {
    /// ログ文頭に出す日本語ラベル。幅は「エラー」が最長なので、描画側でその幅に揃える。
    pub fn label(self) -> &'static str {
        match self {
            LogLevel::Info => "情報",
            LogLevel::Notice => "注意",
            LogLevel::Error => "エラー",
        }
    }
}

/// セッション内イベントログの1件。時刻はアプリ起動からの経過時間で持つ
/// （std のみでは壁時計のローカル時刻表記ができないため。表示は「mm:ss」）。
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct LogEntry {
    pub elapsed: std::time::Duration,
    pub level: LogLevel,
    pub message: String,
}

impl LogEntry {
    /// 表示用の経過時間文字列（「mm:ss」。60分を超えても分側の桁が増えるだけでよい）。
    pub fn timestamp_label(&self) -> String {
        let secs = self.elapsed.as_secs();
        format!("{:02}:{:02}", secs / 60, secs % 60)
    }
}

/// セッション内イベントログ。下ドック（ログパネル）に表示する。
pub struct EventLog {
    started: web_time::Instant,
    pub entries: Vec<LogEntry>,
}

impl Default for EventLog {
    fn default() -> Self {
        Self {
            started: web_time::Instant::now(),
            entries: Vec::new(),
        }
    }
}

impl EventLog {
    /// 保持件数の上限。無制限に溜め続けるとメモリと描画コストが増え続けるため、
    /// 上限を超えたら古いものから捨てて直近の履歴のみ保持する。
    const MAX_ENTRIES: usize = 1000;

    pub fn push(&mut self, level: LogLevel, message: impl Into<String>) {
        let entry = LogEntry {
            elapsed: self.started.elapsed(),
            level,
            message: message.into(),
        };
        self.entries.push(entry);
        if self.entries.len() > Self::MAX_ENTRIES {
            let overflow = self.entries.len() - Self::MAX_ENTRIES;
            self.entries.drain(..overflow);
        }
    }
}

/// 画面はモデルや確定結果を参照し、変更は操作 API に渡す。
///
/// ```compile_fail,E0596
/// let mut app = sepika_app::app::App::default();
/// app.state().model.nodes.clear();
/// ```
///
/// ```compile_fail,E0594
/// let mut app = sepika_app::app::App::default();
/// app.state().scoped.results = None;
/// ```
///
/// ```compile_fail,E0432
/// use sepika_app::solver;
/// ```
#[derive(Default)]
pub struct App {
    changes: Option<Vec<Change>>,
    #[cfg(not(feature = "test-support"))]
    pub(crate) core: AppCore,
    #[cfg(feature = "test-support")]
    #[doc(hidden)]
    pub core: AppCore,
}

impl App {
    /// 指定した鉛直荷重の伝達先と線形応答を作業コピーで求める。保存結果は更新しない。
    pub fn gravity_preview_task(
        &self,
        source: crate::analysis::GravitySource,
    ) -> impl FnOnce() -> Result<crate::analysis::LinearPreview, String> + Send + 'static {
        let model = self.core.model.clone();
        let settings = self.core.analysis_cfg;
        move || {
            sepika_job::segment_analysis::analyze_gravity(&model, &settings, source)
                .map(crate::analysis::LinearPreview::new)
                .map_err(|error| error.to_string())
        }
    }

    /// 現在の建物と解析設定を複製し、指定ケース・組合せの区間応答を別スレッドで求める。
    pub fn linear_preview_task(
        &self,
        case_name: String,
    ) -> impl FnOnce() -> Result<crate::analysis::LinearPreview, String> + Send + 'static {
        let model = self.core.model.clone();
        let settings = self.core.analysis_cfg;
        move || {
            sepika_job::segment_analysis::analyze_segments(&model, &settings, &case_name)
                .map(crate::analysis::LinearPreview::new)
                .map_err(|error| error.to_string())
        }
    }

    /// 候補番号の応答、または None で短期正負の包絡図を選択する。失敗時は元の表示を保つ。
    pub fn linear_selection_task(
        mut preview: crate::analysis::LinearPreview,
        index: Option<usize>,
    ) -> impl FnOnce() -> (crate::analysis::LinearPreview, Result<(), String>) + Send + 'static
    {
        move || {
            let status = preview.select(index);
            (preview, status)
        }
    }

    pub fn state(&self) -> &AppCore {
        &self.core
    }

    pub fn log_message(&mut self, level: LogLevel, message: String) {
        self.core.log.push(level, message);
    }
    pub fn clear_log(&mut self) {
        self.core.log.entries.clear();
    }
    pub fn set_last_error(&mut self, message: String) {
        self.core.scoped.last_error = Some(message);
    }
    pub fn set_last_notice(&mut self, notice: String) {
        self.core.scoped.last_notice = Some(notice);
    }
    pub fn set_design_frame(
        &mut self,
        value: sepika_design_jp::secondary::holding_capacity::FrameType,
    ) {
        if self.core.design_frame != value {
            self.core.design_frame = value;
            self.core.scoped.staleness.unsaved_changes = true;
            self.core.scoped.holding_capacity_source = None;
        }
    }
    pub fn set_design_rank(
        &mut self,
        value: sepika_design_jp::secondary::holding_capacity::MemberRank,
    ) {
        if self.core.design_rank != value {
            self.core.design_rank = value;
            self.core.scoped.staleness.unsaved_changes = true;
            self.core.scoped.holding_capacity_source = None;
        }
    }
    pub fn set_design_rank_auto(&mut self, value: bool) {
        if self.core.design_rank_auto != value {
            self.core.design_rank_auto = value;
            self.core.scoped.staleness.unsaved_changes = true;
            self.core.scoped.holding_capacity_source = None;
        }
    }
    pub fn set_wall_structure(&mut self, value: bool) {
        if self.core.wall_structure != value {
            self.core.wall_structure = value;
            self.core.scoped.staleness.unsaved_changes = true;
            self.core.scoped.holding_capacity_source = None;
        }
    }
    fn ultimate_settings_changed(&mut self, include_bond_changed: bool) {
        self.core.scoped.staleness.unsaved_changes = true;
        if self
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .is_some_and(|s| {
                self.has_bond_records(s.direction, s.ds_conditions.push_sign)
                    || (include_bond_changed && self.bond_members().next().is_some())
            })
        {
            self.core.scoped.holding_capacity_source = None;
        }
    }
    pub fn set_ultimate_include_bond(&mut self, value: bool) {
        if self.core.ultimate_include_bond != value {
            self.core.ultimate_include_bond = value;
            self.ultimate_settings_changed(true);
        }
    }
    pub const ULTIMATE_FACTOR_RANGE: std::ops::RangeInclusive<f64> = 0.1..=2.0;

    pub fn set_ultimate_upper_factor(&mut self, value: f64) {
        if !Self::ULTIMATE_FACTOR_RANGE.contains(&value) {
            self.set_last_error("上限強度倍率は0.1以上2.0以下で入力してください。".into());
            return;
        }
        if self.core.ultimate_upper_factor != value {
            self.core.ultimate_upper_factor = value;
            self.ultimate_settings_changed(false);
        }
    }
    pub fn set_ultimate_biaxial_shear(&mut self, value: bool) {
        if self.core.ultimate_biaxial_shear != value {
            self.core.ultimate_biaxial_shear = value;
            self.ultimate_settings_changed(false);
        }
    }
    pub fn set_ultimate_biaxial_bending(&mut self, value: bool) {
        if self.core.ultimate_biaxial_bending != value {
            self.core.ultimate_biaxial_bending = value;
            self.ultimate_settings_changed(false);
        }
    }
    pub fn set_ultimate_use_pushover(&mut self, value: bool) {
        if self.core.ultimate_use_pushover != value {
            self.core.ultimate_use_pushover = value;
            self.ultimate_settings_changed(false);
        }
    }
}

/// モデルと、解析・設計の状態。
///
/// 直下のフィールドは**モデルに依らない**もの（モデルそのもの・解析条件・設計条件・
/// セッションのイベントログ）に限る。モデルを差し替えると無効になるものは
/// [`ModelScoped`] へ置くこと。
pub struct AppCore {
    pub model: sepika_core::model::Model,
    /// 設計検定の荷重継続性区分（長期／短期）
    pub design_term: LoadTerm,
    /// セッション内イベントログ（下ドックのログパネルに表示）。
    pub log: EventLog,
    /// 保有水平耐力（ルート3）判定の架構種別（Ds 表の行選択）
    pub design_frame: sepika_design_jp::secondary::holding_capacity::FrameType,
    /// 手動指定時に用いる部材ランク。
    pub design_rank: sepika_design_jp::secondary::holding_capacity::MemberRank,
    /// 部材ランクを自動判定する。必要な評価データが不足する場合は採用を保留する。
    pub design_rank_auto: bool,
    /// 耐力壁の種別（WA〜WD）判定で**壁式構造**の列を用いるか。
    /// 告示「耐力壁の種別」表は壁式構造で限界値が厳しい（τu/Fc: WA 0.1・WB 0.125・
    /// WC 0.15）。既定は false（壁式構造以外: WA 0.20・WB 0.25）。
    pub wall_structure: bool,
    /// 矩形RC梁・柱の終局検定に大地震時の付着照査を含めるか。
    pub ultimate_include_bond: bool,
    /// RC柱の静的・両端ヒンジ略算の参考せん断需要に掛ける倍率（既定 1.0）。
    /// 確定総応答では 1.0 を指定する。
    pub ultimate_upper_factor: f64,
    /// 確定総応答を用いる矩形RC柱の弱軸単独のせん断余裕度も算定するか。
    pub ultimate_biaxial_shear: bool,
    /// 矩形・円形RC柱の二軸曲げ余裕度を算定するか。
    pub ultimate_biaxial_bending: bool,
    /// 終局検定の需要に増分解析の確定総応答を使うか（false は静的・両端ヒンジ略算）。
    /// 確定総応答が不足すると未検定になり、静的応答に切り替えない。
    pub ultimate_use_pushover: bool,
    /// 解析タブの設定値
    pub analysis_cfg: AnalysisSettings,
    /// 現在のモデルに紐づく状態。モデルを差し替えると丸ごと破棄される。
    pub scoped: ModelScoped,
}

impl Default for AppCore {
    fn default() -> Self {
        Self {
            model: sepika_core::model::Model::default(),
            design_term: LoadTerm::Long,
            log: EventLog::default(),
            design_frame: sepika_design_jp::secondary::holding_capacity::FrameType::SteelFrame,
            design_rank: sepika_design_jp::secondary::holding_capacity::MemberRank::FA,
            design_rank_auto: false,
            wall_structure: false,
            ultimate_include_bond: true,
            ultimate_upper_factor: 1.0,
            ultimate_biaxial_shear: false,
            ultimate_biaxial_bending: false,
            ultimate_use_pushover: false,
            analysis_cfg: AnalysisSettings::default(),
            scoped: ModelScoped::default(),
        }
    }
}

/// 現在のモデルに紐づく、解析・設計側の状態（モデル従属状態）。
///
type CachedFrameAnalysis = (
    std::sync::Arc<sepika_job::prepare::PreparedFrameAnalysis>,
    u64,
);

type FramePreparationState = Result<CachedFrameAnalysis, (u64, String)>;

/// モデルを差し替えると意味を失うものだけをここへ置く。解析結果・準備計算・診断・
/// 再計算要否・実行中ジョブのほか、「そのモデルに対して選んだもの」（プロジェクト
/// ファイルのパス・波形ライブラリの選択）と、直近の操作に対する報告
/// （`last_error`・`last_notice`・`combo_error`）を含む。
///
/// [`App::load_model`] が `Default::default()` の代入で丸ごと破棄するため、
/// ここへ足したフィールドは自動的にリセット対象になる。
pub struct ModelScoped {
    rc_bond_records: result_validity::RcBondRecords,
    pub(crate) reference_preparation_revisions: u64,
    pub(crate) recorded_revision: u64,
    pub reference_session: String,
    pub(crate) applying_result_source: Option<references::InputReference>,
    pub references: references::ProjectReferences,
    pub results: Option<ResultsBundle>,
    /// 表示中の立体時刻歴振動ケース ID。
    pub view_vibration_case: Option<VibrationCaseId>,
    /// 表示中の質点系振動ケース ID。
    pub view_lumped_vibration_case: Option<LumpedVibrationCaseId>,
    pub undo: UndoStack,
    /// 最後に実行した静的解析結果（荷重ケース／荷重組合せ）
    pub last_static: Option<StaticKey>,
    /// 解析実行中のエラーメッセージ
    pub last_error: Option<String>,
    /// 解析実行中の注意メッセージ（エラーではないが利用者に知らせたい事項。
    /// 例: 精算周期(SemiPrecise)選択時に固有値解析が未実行で EX/EY の地震荷重が
    /// 更新されなかった旨）。ステータスバーは白文字、ログ側で情報色を付ける。
    /// `last_error` とは別枠。
    pub last_notice: Option<String>,
    /// 保存成果を除外した計算契約の理由。明示再計算まで表示する。
    pub result_contract_notice: Option<String>,
    /// 実行中のバックグラウンド解析ジョブ（増分解析・時刻歴・静的解析の単体実行と
    /// 一括解析）。
    /// 完了は `poll_job` で検知して結果を適用する。
    ///
    /// モデル差し替えで破棄する。残したままだと、差し替え前のモデルで計算中の結果が完了時に
    /// `poll_job` 経由で新モデルへ「最新結果」として適用され、別モデルの変位・応力が
    /// stale 警告なしに表示される（受信側 `Receiver` の破棄だけでよい。ワーカー
    /// スレッドの送信は失敗して静かに終了する）。
    pub job: Option<AnalysisJob>,
    /// 保存サイズ超過時の保存保留（保存先パス, 解析結果の直列化サイズ `[MB]`）。
    /// セットされている間は「時刻歴の詳細記録を保存に含めますか？」の確認
    /// ダイアログを表示し、選択に応じて含めて保存／除外して保存／キャンセル。
    ///
    /// モデル差し替えで破棄する（差し替え前のモデル用に選んだパスへ保存して
    /// しまうのを防ぐ）。
    pub pending_save_recording: Option<(std::path::PathBuf, u64)>,
    /// 版・入力荷重の除去確認（編集、診断、プレビュー時の revision）。
    pub pending_plate_loss_edit: Option<(Box<dyn sepika_edit::EditCommand>, String, u64)>,
    /// stale（要再計算）状態と最終実行時刻
    pub staleness: Staleness,
    /// モデル整合性チェック（診断）の結果一覧。`run_diagnostics` で再構築する。
    pub diagnostics: Vec<Diagnostic>,
    diagnostic_revision: u64,
    diagnostic_attempts: Vec<diagnostics::Attempt>,
    review_diagnostics: Vec<diagnostics::Review>,
    report_info: ReportInfo,
    pub saved_diagnostics: Vec<diagnostics::DiagnosticSection>,
    preparation_diagnostics: Option<diagnostics::DiagnosticSection>,
    preparation_notices: Vec<Diagnostic>,
    /// 準備計算（解析前の前処理）の結果。解析前に階の分布・剛域・Ai 分布・
    /// 荷重集計を確認するために保持する。`run_preparation`／
    /// 各解析実行時の `ensure_preparation` で再構築する。
    pub preparation: Option<PreparationResult>,
    prepared_frame_analysis: Option<FramePreparationState>,
    pub ds_wall_details: Vec<String>,
    pub ds_column_details: Vec<String>,
    pub holding_capacity_source: Option<HoldingCapacitySource>,
    /// 質点系（串団子）時刻歴応答の結果（結果タブ「質点系」で表示。bundle と同内容）。
    pub stick_response: Option<sepika_solver::dynamic::lumped_mass::StickResponse>,
    /// 質点系時刻歴の波形ライブラリ選択（立体時刻歴とは独立）。
    pub lumped_wave_library_selection: Option<String>,
    pub lumped_wave_library_selected_sha256: Option<String>,
    /// 現在のプロジェクトファイル（.ovika）パス。未保存なら None。
    pub project_path: Option<std::path::PathBuf>,
    /// 結果タブ・設計タブで表示中の増分解析方向（既定 X）。
    pub pushover_view_dir: SeismicDir,
    /// 波形ライブラリ（`sepika_io::wave_library`）で選択中の波形ファイル名。
    /// 「▶ 選択した波形で実行」で使う波形を指し、`.ovika` にも同梱する
    /// （次回開いたときに自動で同じ波形を参照できるようにするため。
    /// `SavedAnalysisSettings::wave_name`）。
    ///
    /// そのモデルに対して選んだものなので、モデル差し替えで破棄する。残すと、波形を
    /// 選択したプロジェクト A の後に別のプロジェクト B を開いたとき、B では一度も
    /// 選んでいない波形が A の選択のまま持ち越され、B を保存すると実際には使って
    /// いない波形が B 側に記録される。質点系の
    /// [`ModelScoped::lumped_wave_library_selection`] も同じ理由で破棄する。
    pub wave_library_selection: Option<String>,
    /// `wave_library_selection` を最後に実行／読込復元した時点のライブラリ内
    /// ファイルの SHA-256。プロジェクト読込時、ライブラリ側のファイルが同名の
    /// まま差し替えられていないかを検証するために使う
    /// （`SavedAnalysisSettings::wave_sha256`）。
    pub wave_library_selected_sha256: Option<String>,
    /// 自動荷重同期（`sync_auto_load_cases_action`）が最後に行われた時点の
    /// モデル＋関連設定のハッシュ。次回呼び出し時に現在のハッシュと一致すれば
    /// DL/LL/EX/EY の再計算（床格子サブFEM解析等）を丸ごとスキップする。
    /// モデルの新規作成・読込では `None` にリセットする（永続化しない）。
    pub auto_load_sync_hash: Option<u64>,
    auto_load_frame_preparation: Option<sepika_job::prepare::FramePreparation>,
    /// 最後の準備計算で生成した仕口パネルの諸元（節点 index の昇順）。
    /// 準備計算の結果タブに一覧表示する。永続化しない（モデルから毎回再生成する）。
    pub generated_panels: Vec<sepika_element::springs::panel_gen::GeneratedPanel>,
    /// 荷重組合せの自動生成に固有のエラー（荷重組合せ欄にだけ表示する）。
    /// `last_error` はステータスバー共用の単一スロットのため、これを組合せ欄へ
    /// そのまま出すと他の操作のエラーが無関係な欄に現れる。
    pub combo_error: Option<String>,
    /// 未設定の割当領域について利用者が続行を確認した時点の対象 ID 集合
    /// （床板・壁版別）。この集合と一致する間は確認を省略する。モデルが変わって
    /// 未設定集合が変われば再確認する。
    pub unset_regions_ack: Option<(
        Vec<sepika_core::ids::FloorPlateAssignmentRegionId>,
        Vec<sepika_core::ids::WallPlateAssignmentRegionId>,
    )>,
    /// 未設定の割当領域の確認待ちになっている解析実行。`None` なら確認待ちはない。
    pub pending_unset_analysis: Option<PendingAnalysis>,
}

impl Default for ModelScoped {
    fn default() -> Self {
        Self {
            rc_bond_records: Default::default(),
            reference_preparation_revisions: 0,
            recorded_revision: 0,
            reference_session: uuid::Uuid::new_v4().to_string(),
            references: references::ProjectReferences::default(),
            applying_result_source: None,
            results: None,
            view_vibration_case: None,
            view_lumped_vibration_case: None,
            undo: UndoStack::new(),
            last_static: None,
            last_error: None,
            last_notice: None,
            result_contract_notice: None,
            job: None,
            pending_save_recording: None,
            pending_plate_loss_edit: None,
            staleness: Staleness::default(),
            diagnostics: Vec::new(),
            diagnostic_revision: 0,
            diagnostic_attempts: Vec::new(),
            review_diagnostics: Vec::new(),
            report_info: ReportInfo::default(),
            saved_diagnostics: Vec::new(),
            preparation_diagnostics: None,
            preparation_notices: Vec::new(),
            preparation: None,
            prepared_frame_analysis: None,
            ds_wall_details: Vec::new(),
            ds_column_details: Vec::new(),
            holding_capacity_source: None,
            stick_response: None,
            lumped_wave_library_selection: None,
            lumped_wave_library_selected_sha256: None,
            project_path: None,
            pushover_view_dir: SeismicDir::X,
            wave_library_selection: None,
            wave_library_selected_sha256: None,
            auto_load_sync_hash: None,
            auto_load_frame_preparation: None,
            generated_panels: Vec::new(),
            combo_error: None,
            unset_regions_ack: None,
            pending_unset_analysis: None,
        }
    }
}

#[cfg(test)]
use sepika_core::model::{EX_CASE_NAME, EY_CASE_NAME};

pub mod calculation_records;
pub mod references;
#[cfg(not(target_arch = "wasm32"))]
pub use sepika_io::recovery::Recovery;
mod report;
pub use report::{
    DrawingSnapshot, LoadBasis, PrintOptions, ReportCoverage, ReportDetail, ReportFormat,
    ReportInfo, ReportMaterial, ReportOptions, ReportOutput, ReportRequirement, ReportRoute,
    ReportSnapshot, RequirementReview,
};
pub mod result_validity;
pub use result_validity::INVALID_CHECK_COMPONENTS;
pub use result_validity::{rc_beam_confirmations, rc_bond, HoldingEvaluationInput, ResultInputKey};
use sepika_job::holding::points::HoldingCapacitySource;
mod actions;
pub mod diagnostics;
pub use actions::design::{
    ColumnConfirmationView, HoldingInputs, HoldingPointDraft, HoldingReview,
};
pub use actions::EditPreview;
use diagnostics::DiagnosticScope;
mod preparation;

pub use preparation::{
    ai_mode_label, load_case_kind_label, member_kind_label, member_rank_label, soil_class_label,
    steel_member_use_label, story_level_kind_label, story_structure_label, zone_source_label,
};

#[cfg(test)]
mod tests;
pub mod vibration;
#[cfg(test)]
mod wall_material_tests;

#[cfg(test)]
mod assignment_identity_tests;
#[cfg(test)]
mod beam_placement_tests;
#[cfg(test)]
mod girder_weight_tests;
#[cfg(test)]
mod rc_wall_direction_tests;
#[cfg(test)]
mod slab_placement_tests;
#[cfg(test)]
mod stale_auto_load_save_tests;

#[cfg(test)]
pub(crate) mod design_input_tests;
#[cfg(test)]
mod member_load_direction_acceptance_tests;
#[cfg(test)]
mod result_contract_tests;
#[cfg(test)]
pub(crate) mod shear_area_acceptance_tests;

#[cfg(test)]
pub(crate) mod signed_q0_acceptance_tests;

#[cfg(test)]
#[path = "../../tests/support/holding_column_rank.rs"]
mod holding_column_rank;
#[cfg(test)]
mod rc_wall_cracking_tests;
#[cfg(test)]
pub(crate) mod rc_wall_side_column_tests;

#[cfg(test)]
mod time_history_tests;
#[cfg(test)]
mod vibration_ownership_tests;

#[cfg(test)]
mod beam_bolt_tests;
#[cfg(test)]
mod post_design_tests;

#[cfg(test)]
pub(crate) mod rc_beam_asymmetric_tests;
#[cfg(test)]
pub(crate) mod rc_column_boundary_tests;
#[cfg(test)]
mod rc_column_ductility_tests;
#[cfg(test)]
pub(crate) mod steel_beam_span_tests;
#[cfg(test)]
pub(crate) mod steel_column_k_tests;
#[cfg(test)]
pub(crate) mod steel_column_span_tests;

#[cfg(test)]
#[path = "../../tests/support/ovika_test_helpers.rs"]
mod ovika_test_helpers;

/// セッションの操作中に生じた変更。発生順に返す。
pub enum Change {
    ModelLoaded,
    Edited { boundaries: bool },
    HistoryChanged,
    AssignmentsRebuilt,
    NodesRenumbered,
    StaticSelected(StaticKey),
    StaticRemoved(StaticRemap),
    Error,
}

/// 解析結果を除外した後の格納位置への対応。
pub struct StaticRemap {
    cases: Vec<StaticCaseKey>,
    combos: Vec<Option<usize>>,
}

impl StaticRemap {
    pub fn resolve(&self, key: Option<StaticKey>) -> Option<StaticKey> {
        match key? {
            StaticKey::Case(k) if self.cases.contains(&k) => None,
            StaticKey::Combo(i) => self.combos.get(i)?.map(StaticKey::Combo),
            k => Some(k),
        }
    }
}

impl App {
    /// 操作の戻り値と、その操作が引き起こした変更を返す。
    pub fn observe<T>(&mut self, operation: impl FnOnce(&mut Self) -> T) -> (T, Vec<Change>) {
        let outer = self.changes.replace(Vec::new());
        let result = operation(self);
        (
            result,
            std::mem::replace(&mut self.changes, outer).unwrap_or_default(),
        )
    }
    fn notify(&mut self, change: Change) {
        if let Some(events) = &mut self.changes {
            events.push(change);
        }
    }
}

#[cfg(feature = "test-support")]
impl AnalysisJob {
    pub fn replace_receiver(&mut self, rx: std::sync::mpsc::Receiver<JobResult>) {
        self.rx = rx;
    }
}

#[cfg(any(test, feature = "test-support"))]
pub mod test_support;

#[cfg(test)]
impl App {
    pub(crate) fn session_mut(&mut self) -> &mut Self {
        self
    }
}
