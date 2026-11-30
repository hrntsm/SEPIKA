use std::time::SystemTime;

use sepika_core::ids::{
    ElemId, LoadCaseId, LumpedVibrationCaseId, MaterialId, NodeId, SectionId, VibrationCaseId,
};
use sepika_design_jp::LoadTerm;
use sepika_edit::UndoStack;
use sepika_solver::statics::analysis::{AiMode, Analysis, SeismicDir};

/// 解析条件。
pub use sepika_job::settings::{AnalysisSettings, ThDampingModel, ThDir};

/// 工程タブ。進行ロックしない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Tab {
    #[default]
    Model,
    Loads,
    Analysis,
    Results,
    Design,
    Report,
}

/// モデルタブ内のサブタブ。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ModelTab {
    #[default]
    Nodes,
    BoundaryConditions,
    Members,
    Sections,
    Materials,
    Slabs,
    /// 壁版（断面・開口・柱際スリット・取付き先）
    WallPlates,
    /// 部材付帯情報（ハンチ・継手位置）
    MemberDetails,
    /// S造検定属性（継手・スカラップ欠損率、横座屈長さ・座屈長さの直接入力）
    SteelAttrs,
    SrcJointHoops,
    /// 通り芯（各通りの呼称。構造計算には用いない）
    Axes,
}

/// 下ドックのタブ。ログに加え、横幅を要する編集テーブルを収容する
/// （横長テーブルは幅の狭い左ドックより下ドックの方が視認性が良い）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum BottomTab {
    #[default]
    Log,
    /// モデル編集テーブル（節点・部材・断面…の ModelTab サブタブ群）
    Model,
    /// 荷重編集テーブル
    Loads,
    /// モデル整合性チェック（診断）一覧
    Diagnostics,
    /// 準備計算の結果（階の分布・剛域・Ai 分布・荷重集計）
    Preparation,
}

/// 左ドックのパネル。左右のアイコン列で切り替える。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum LeftPanel {
    #[default]
    Navigator,
    /// 作成パレット（梁・壁・スラブ作成モードと断面割当）
    DrawTools,
}

/// 右ドックのパネル。右のアイコン列で切り替える。
///
/// 一貫計算の手順は ① 準備計算（解析入力の確定）と、静的・固有値・増分・時刻歴・
/// 質点系の各解析パネルに分ける。① と各解析の並びは右アイコン列（上から準備計算の次に
/// 静的・固有値・増分・時刻歴・質点系）で示す。どのパネルも 3D を見ながら設定・実行できる
/// よう右ドックに置く。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum RightPanel {
    #[default]
    Inspector,
    /// ① 準備計算（地震力の算定諸元・計算条件・階の定義と、その実行）
    Preparation,
    /// 静的解析（荷重ケース・荷重組合せの実行）
    Static,
    /// 固有値解析
    Eigen,
    /// 増分解析（プッシュオーバー）
    Pushover,
    /// 時刻歴応答解析
    TimeHistory,
    /// 質点系（せん断串）
    LumpedMass,
}

/// 結果タブ内の切替（3D 各種図・時刻歴グラフ・増分解析曲線）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ResultsView {
    #[default]
    Spatial,
    TimeHistory,
    Pushover,
    /// 質点系（串団子）モデル（増分解析から生成）。
    LumpedMass,
}

/// 設計タブ内の切替（検定表・終局検定表・MN相関曲面ビュー・数量積算）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DesignView {
    #[default]
    Table,
    /// 終局検定（終局せん断・付着余裕度）。
    Ultimate,
    MnSurface,
    /// 数量積算（部位別の概算数量）。
    Quantities,
}

/// ナビゲータ（左ペイン）。階/部材群/ケース系の選択状態。
#[derive(Default)]
pub struct Navigator {
    pub expanded_floors: bool,
    pub expanded_groups: bool,
    pub expanded_load_cases: bool,
    pub expanded_result_cases: bool,
    pub focus_section: Option<SectionId>,
    pub focus_material: Option<MaterialId>,
    pub focus_load_case: Option<LoadCaseId>,
    /// ナビゲータで選択中の結果表示対象（静的ケース／荷重組合せ）
    pub focus_result: Option<StaticKey>,
    /// ナビゲータで選択中の立体振動ケース
    pub focus_vibration_case: Option<VibrationCaseId>,
    /// ナビゲータで選択中の質点系振動ケース
    pub focus_lumped_vibration_case: Option<LumpedVibrationCaseId>,
}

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
    pub(crate) data: T,
    pub(crate) checkpoint_step: Option<u64>,
    pub(crate) source: TimeHistorySource,
}

/// 時刻歴成果の入力識別と開始時の対象ケース。
#[derive(Clone)]
pub struct TimeHistorySource {
    pub(crate) raw_identity: String,
    pub(crate) cfg: AnalysisSettings,
    pub(crate) wave_name: String,
    pub(crate) identity: String,
    pub(crate) analysis_identity: String,
    pub(crate) dependency_identity: Option<String>,
    pub(crate) target: Option<u32>,
}

/// 3D ビューでクリックした割当領域（床板・壁版の割当ダイアログの対象）。
#[cfg(feature = "gui")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegionAssignTarget {
    Floor(sepika_core::ids::FloorPlateAssignmentRegionId),
    Wall(sepika_core::ids::WallPlateAssignmentRegionId),
}

/// 3D で二次部材の配置作業範囲として選んだ親領域。
#[cfg(feature = "gui")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorkScope {
    /// 床領域（小梁の作業範囲）。
    Floor(sepika_core::ids::FloorRegionId),
    /// 壁領域（間柱の作業範囲）。
    Wall(sepika_core::ids::WallRegionId),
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
    pub(crate) frame_preparation_stale: bool,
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
        self.last_run = Some(SystemTime::now());
    }
}

/// 診断の重要度。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiagSeverity {
    Error,
    Warning,
    Info,
}

/// 診断が指す対象（クリックで 3D 選択・インスペクタへ反映するために持つ）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiagTarget {
    Node(NodeId),
    Member(ElemId),
}

/// モデル整合性チェックの結果1件。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Diagnostic {
    pub severity: DiagSeverity,
    pub message: String,
    pub target: Option<DiagTarget>,
}

#[derive(Default, Debug, PartialEq, Eq)]
pub enum GeometrySelection {
    #[default]
    None,
    Nodes {
        ids: Vec<NodeId>,
        active: Option<NodeId>,
    },
    Members {
        ids: Vec<ElemId>,
        active: Option<ElemId>,
    },
    SecondaryMember {
        id: sepika_core::ids::SecondaryMemberId,
    },
}

impl GeometrySelection {
    pub fn nodes(&self) -> &[NodeId] {
        match self {
            Self::Nodes { ids, .. } => ids,
            _ => &[],
        }
    }

    pub fn members(&self) -> &[ElemId] {
        match self {
            Self::Members { ids, .. } => ids,
            _ => &[],
        }
    }

    pub fn active_node(&self) -> Option<NodeId> {
        match self {
            Self::Nodes { active, .. } => *active,
            _ => None,
        }
    }

    pub fn active_member(&self) -> Option<ElemId> {
        match self {
            Self::Members { active, .. } => *active,
            _ => None,
        }
    }

    pub fn active_secondary_member(&self) -> Option<sepika_core::ids::SecondaryMemberId> {
        match self {
            Self::SecondaryMember { id } => Some(*id),
            _ => None,
        }
    }

    pub fn select_nodes(&mut self, mut ids: Vec<NodeId>, active: Option<NodeId>) {
        ids.sort_unstable();
        ids.dedup();
        *self = if ids.is_empty() {
            Self::None
        } else {
            Self::Nodes {
                active: active.filter(|id| ids.contains(id)),
                ids,
            }
        };
    }

    pub fn select_members(&mut self, mut ids: Vec<ElemId>, active: Option<ElemId>) {
        ids.sort_unstable();
        ids.dedup();
        *self = if ids.is_empty() {
            Self::None
        } else {
            Self::Members {
                active: active.filter(|id| ids.contains(id)),
                ids,
            }
        };
    }
}

/// 小梁設計結果の対象（二次部材の安定 ID）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum BeamCheckTarget {
    /// 二次部材小梁。安定 ID で識別する（リビルドで走査順が変わっても安定）。
    SecondaryBeam {
        member: sepika_core::ids::SecondaryMemberId,
    },
    /// 二次部材間柱。現状は常に「未」（軸力・面外曲げの検定が未対応）。
    /// 表から消すと検定されていないことに気づけないため、行としては残す。
    SecondaryPost {
        member: sepika_core::ids::SecondaryMemberId,
    },
}

/// 床の中での小梁設計結果1件（`(代表床板 id, 対象, 設計結果)`）。
///
/// 所属領域も分配代表も無いときは `None`。
pub type BeamCheck = (
    Option<sepika_core::ids::SlabId>,
    BeamCheckTarget,
    sepika_design_jp::floor::BeamDesignResult,
);
/// スラブ（床板）設計結果1件（`(床板 id, 設計結果)`）。
pub type SlabCheck = (
    sepika_core::ids::SlabId,
    sepika_design_jp::floor::SlabDesignResult,
);

#[cfg(feature = "gui")]
pub(crate) const DESIGNATED_SECTION_SCOPE: &str =
    "大梁・柱の通常断面検定は指定断面のみです。部材全長の適合を示しません。長期せん断やたわみ等は各照査の規則によります。";

pub(crate) fn designated_section_member(model: &sepika_core::model::Model, id: ElemId) -> bool {
    use sepika_design_jp::MemberKind;
    model.element(id).is_some_and(|elem| {
        matches!(
            MemberKind::try_of_element(elem, model),
            Ok(MemberKind::Girder | MemberKind::Column)
        )
    })
}

/// 1 検定位置の結果（部材内の位置 `xi` と検定結果/検定不能）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PositionCheck {
    /// 部材軸方向の無次元位置 (0.0=始端, 1.0=終端)。
    pub xi: f64,
    pub outcome: sepika_design_jp::CheckOutcome,
}

/// 1 部材分の断面検定結果（検定位置の列。`positions` は `xi` 昇順）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberChecks {
    pub elem: ElemId,
    pub positions: Vec<PositionCheck>,
}

/// 節点単位の検定（柱梁接合部・パネルゾーン・耐震壁など）。
/// `label` は「接合部(RC)」等の種別表示用。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct JointCheck {
    pub node: sepika_core::ids::NodeId,
    pub label: String,
    pub outcome: sepika_design_jp::CheckOutcome,
}

/// フラットな `(部材, 位置, 検定結果)` の列を部材単位にグループ化し、部材内を
/// `xi` 昇順に並べ替える（`run_design_check` での検定結果組み立てに使う）。
/// 部材の出現順は入力列での初出順を保つ。
pub(crate) fn group_member_checks(
    flat: Vec<(ElemId, f64, sepika_design_jp::CheckOutcome)>,
) -> Vec<MemberChecks> {
    let mut order: Vec<ElemId> = Vec::new();
    let mut by_elem: std::collections::HashMap<ElemId, Vec<PositionCheck>> =
        std::collections::HashMap::new();
    for (elem, xi, outcome) in flat {
        by_elem
            .entry(elem)
            .or_insert_with(|| {
                order.push(elem);
                Vec::new()
            })
            .push(PositionCheck { xi, outcome });
    }
    order
        .into_iter()
        .map(|elem| {
            let mut positions = by_elem.remove(&elem).unwrap_or_default();
            positions.sort_by(|a, b| a.xi.partial_cmp(&b.xi).unwrap_or(std::cmp::Ordering::Equal));
            MemberChecks { elem, positions }
        })
        .collect()
}

/// プロジェクトファイル（.ovika）へ保存する解析結果一式。
///
/// 結果本体（[`ResultsBundle`]）に加えて、復元後に結果タブ・設計タブが
/// 保存時と同じ表示になるよう表示状態（`last_static`）と最終実行時刻も持つ。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SavedResults {
    pub bundle: ResultsBundle,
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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub(crate) src_column_route21: Vec<src_column_route21::Route21Registration>,
    pub cfg: AnalysisSettings,
    #[serde(default)]
    pub design_settings: Option<study::StudySettings>,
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
    pub reference_vibration_settings: Vec<(result_validity::ResultInputKey, AnalysisSettings)>,
    #[serde(default)]
    pub reference_runs: Vec<(result_validity::ResultInputKey, String)>,
    #[serde(default)]
    pub reference_sources: Vec<(result_validity::ResultInputKey, references::InputReference)>,
    #[serde(default)]
    pub holding_evaluations: Vec<result_validity::HoldingEvaluationInput>,
    #[serde(default)]
    pub(crate) src_pushover_negative: Vec<(
        SeismicDir,
        AnalysisSettings,
        sepika_solver::nonlinear::pushover::PushoverResult,
    )>,
    pub statics: Vec<(StaticCaseKey, sepika_solver::statics::linear::StaticOnce)>,
    /// 荷重組合せの解析結果（組合せ名で保持）
    pub combos: Vec<(String, sepika_solver::statics::linear::StaticOnce)>,
    pub modal: Option<sepika_solver::dynamic::eigen::ModalResult>,
    pub member_forces: Vec<(ElemId, sepika_element::frame::beam::MemberForces)>,
    /// 仕口パネルのせん断モーメント `{MSX, MSY}` [N·mm]（接合部の節点ごと）。
    /// `member_forces` と同じく、直近に表示している静的結果のものを保持する。
    /// S 造パネルゾーン検定の設計用パネルモーメント `pM` に用いる。
    #[serde(default)]
    pub panel_moments: Vec<(sepika_core::ids::NodeId, [f64; 2])>,
    /// 部材単位の断面検定結果（部材ごとに検定位置をグループ化）。
    pub member_checks: Vec<MemberChecks>,
    /// 節点単位の検定結果（柱梁接合部・パネルゾーンなど）。
    pub joint_checks: Vec<JointCheck>,
    pub wall_checks: Vec<sepika_design_jp::wall_check::WallCheck>,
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
    pub(crate) input_records: Vec<(ResultInputKey, Vec<u8>)>,
    /// 検定成功時に採用した架構応力源。直接床板・小梁検定では None。
    #[serde(default)]
    pub(crate) design_source: Option<ResultInputKey>,
    /// 生成時の解析契約版。欠落は版不明であり、現行版へ補完しない。
    #[serde(default)]
    pub analysis_contract_version: Option<u32>,
    /// 生成時の検定契約版。解析とは独立して完全一致を要求する。
    #[serde(default)]
    pub design_contract_version: Option<u32>,
    /// 通常の短期RC柱検定に付記する靱性推奨の比較結果。
    #[serde(default)]
    pub rc_column_ductility_advisories: Vec<sepika_design_jp::RcColumnDuctilityAdvisory>,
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

/// 一括解析（`App::run_static_all`）の計算結果。荷重ケース単体と、その線形和で
/// 得た荷重組合せの両方を運ぶ。
#[derive(Default)]
pub struct StaticAllComputed {
    /// 荷重ケース単体の結果（格納キーと結果）。
    pub cases: Vec<(
        StaticCaseKey,
        Result<sepika_solver::statics::linear::StaticOnce, String>,
    )>,
    /// 荷重組合せの結果（組合せ名と結果）。
    pub combos: Vec<(
        String,
        Result<sepika_solver::statics::linear::StaticOnce, String>,
    )>,
}

/// バックグラウンド解析ジョブ（増分解析／時刻歴／静的解析の単体実行・一括解析）が
/// 送る結果。
pub enum JobResult {
    Pushover(Box<Result<sepika_solver::nonlinear::pushover::PushoverResult, String>>),
    SrcPushover {
        result: Box<Result<sepika_solver::nonlinear::pushover::PushoverResult, String>>,
        conditions: AnalysisSettings,
        input: Vec<u8>,
    },
    /// 固有値解析（モード数は起動時の `analysis_cfg.n_modes`）。
    Modal(Result<sepika_solver::dynamic::eigen::ModalResult, String>),
    /// 時刻歴応答解析。`ResponseResult` は詳細記録を含み大きいため Box で運ぶ。
    TimeHistory(
        Box<Result<sepika_solver::dynamic::timehistory::ResponseResult, String>>,
        Box<TimeHistorySource>,
    ),
    LinearCheckpoint(
        Box<Result<sepika_job::time_history_restart::LinearTimeHistoryCheckpoint, String>>,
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
        res: Result<sepika_solver::statics::linear::StaticOnce, String>,
    },
    /// 単一の荷重組合せ解析（`bundle.combos` の名前一致検索で格納位置を決める）。
    Combo {
        name: String,
        res: Result<sepika_solver::statics::linear::StaticOnce, String>,
    },
    /// 一括解析（全荷重ケース単体＋全荷重組合せ）。`computed` は
    /// `Analysis::prepare` 失敗時（全件アボート）と個別解析結果の両方を運ぶ。
    /// `pre_errors` は UI スレッドで事前フィルタした「空の水平力ケース参照」等の
    /// エラーメッセージ。
    StaticAll {
        computed: Result<StaticAllComputed, String>,
        pre_errors: Vec<String>,
        excluded: (Vec<StaticCaseKey>, Vec<String>),
    },
}

/// バックグラウンド解析ジョブ。重い解析(増分解析・時刻歴・静的解析の単体実行と
/// 一括解析)を UI スレッドから逃がす。
/// 結果は poll_job で受け取り適用する。
pub struct AnalysisJob {
    reference_source: references::InputReference,
    pub label: &'static str,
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

    /// レベル色。文頭ラベル・時刻・本文のすべてに付ける。
    #[cfg(feature = "gui")]
    pub fn color(self) -> egui::Color32 {
        match self {
            LogLevel::Error => crate::theme::ERROR_RED,
            LogLevel::Notice => crate::theme::WARN_TEXT,
            LogLevel::Info => crate::theme::UI_TEXT,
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
    started: std::time::Instant,
    pub entries: Vec<LogEntry>,
    retained_entries: Option<Vec<LogEntry>>,
}

impl Default for EventLog {
    fn default() -> Self {
        Self {
            started: std::time::Instant::now(),
            entries: Vec::new(),
            retained_entries: None,
        }
    }
}

impl EventLog {
    /// 保持件数の上限。無制限に溜め続けるとメモリと描画コストが増え続けるため、
    /// 上限を超えたら古いものから捨てて直近の履歴のみ保持する。
    const MAX_ENTRIES: usize = 1000;

    pub(crate) fn begin_recording(&mut self) {
        if self.retained_entries.is_none() {
            self.retained_entries = Some(self.entries.clone());
        }
    }
    pub(crate) fn finish_recording(&mut self) -> Vec<LogEntry> {
        self.retained_entries
            .take()
            .unwrap_or_else(|| self.entries.clone())
    }
    pub fn push(&mut self, level: LogLevel, message: impl Into<String>) {
        let entry = LogEntry {
            elapsed: self.started.elapsed(),
            level,
            message: message.into(),
        };
        if let Some(retained) = &mut self.retained_entries {
            retained.push(entry.clone());
        }
        self.entries.push(entry);
        if self.entries.len() > Self::MAX_ENTRIES {
            let overflow = self.entries.len() - Self::MAX_ENTRIES;
            self.entries.drain(..overflow);
        }
    }

    /// 下ドックのログ一覧。件ごとにゼブラし、レベル列は「エラー」幅で固定する。
    #[cfg(feature = "gui")]
    pub fn show(&self, ui: &mut egui::Ui) {
        if self.entries.is_empty() {
            ui.colored_label(crate::theme::UI_MUTED, "ログはまだありません");
            return;
        }

        let font_id = egui::TextStyle::Body.resolve(ui.style());
        let measure = |text: &str| {
            ui.painter()
                .layout_no_wrap(text.to_owned(), font_id.clone(), egui::Color32::WHITE)
                .size()
                .x
        };
        let level_w = measure(LogLevel::Error.label());
        let time_w = measure("[000:00]");
        let line_h = ui.text_style_height(&egui::TextStyle::Body);

        egui::ScrollArea::vertical()
            .id_salt("bottom_log")
            .auto_shrink([false, false])
            .stick_to_bottom(true)
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                for (i, entry) in self.entries.iter().enumerate() {
                    let bg = if i % 2 == 1 {
                        crate::theme::lighten(crate::theme::UI_BACKGROUND, 0.6)
                    } else {
                        crate::theme::WHITE
                    };
                    let color = entry.level.color();
                    egui::Frame::new()
                        .fill(bg)
                        .inner_margin(egui::Margin::symmetric(4, 2))
                        .show(ui, |ui| {
                            ui.set_min_width(ui.available_width());
                            ui.horizontal_top(|ui| {
                                ui.allocate_ui(egui::vec2(level_w, line_h), |ui| {
                                    ui.set_min_width(level_w);
                                    ui.label(egui::RichText::new(entry.level.label()).color(color));
                                });
                                ui.allocate_ui(egui::vec2(time_w, line_h), |ui| {
                                    ui.set_min_width(time_w);
                                    ui.label(
                                        egui::RichText::new(format!(
                                            "[{}]",
                                            entry.timestamp_label()
                                        ))
                                        .color(color),
                                    );
                                });
                                ui.add(
                                    egui::Label::new(
                                        egui::RichText::new(&entry.message).color(color),
                                    )
                                    .wrap(),
                                );
                            });
                        });
                }
            });
    }
}

/// アプリケーション全体の状態。
///
/// モデルと解析・設計の状態（[`AppCore`]）と、画面の状態（[`UiState`]）に分ける。
/// どちらも「現在のモデルに紐づく状態（モデル従属状態）」を専用の構造体
/// （[`ModelScoped`]／[`UiModelScoped`]）へ隔離しており、モデルを差し替えたときの
/// 破棄は [`App::load_model`] の 2 行（`scoped` へ `Default::default()` を代入）で完結する。
/// フィールドを追加するときは「モデルを差し替えたら捨てるか」を決めるだけでよく、
/// リセット処理へ書き足す必要はない（書き漏らしが起こりえない）。
#[derive(Default)]
pub struct App {
    pub studies: study::Studies,
    /// モデルと解析・設計の状態。
    pub core: AppCore,
    /// 画面の状態。
    pub ui: UiState,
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
    /// 保有水平耐力（ルート3）判定の部材ランク（Ds 表の列選択）。
    /// `design_rank_auto == true` の場合はフォールバック用（幅厚比を算定できない
    /// 層のみに適用される）。
    pub design_rank: sepika_design_jp::secondary::holding_capacity::MemberRank,
    /// 保有水平耐力（ルート3）の部材ランクを鋼部材の幅厚比から自動判定するか（UI-13）。
    /// true の場合、鋼部材かつ断面形状(`Section.shape`)を持つ部材について
    /// 構造規定の幅厚比表（`steel_width_thickness_rank`）で算定し、
    /// 算定できなかった層のみ `design_rank`（選択値）にフォールバックする。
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
    pub(crate) route21_registrations: Vec<src_column_route21::Route21Registration>,
    pub(crate) reference_preparation_revisions: u64,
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
    pub linear_checkpoint: Option<sepika_job::time_history_restart::LinearTimeHistoryCheckpoint>,
    pub checkpoint_stop_step: u64,
    /// 保存サイズ超過時の保存保留（保存先パス, 解析結果の直列化サイズ `[MB]`）。
    /// セットされている間は「時刻歴の詳細記録を保存に含めますか？」の確認
    /// ダイアログを表示し、選択に応じて含めて保存／除外して保存／キャンセル。
    ///
    /// モデル差し替えで破棄する（差し替え前のモデル用に選んだパスへ保存して
    /// しまうのを防ぐ）。
    pub pending_save_recording: Option<(std::path::PathBuf, u64)>,
    /// 版・入力荷重の除去確認（編集、診断、プレビュー時の revision）。
    #[cfg(feature = "gui")]
    pub pending_plate_loss_edit: Option<(Box<dyn sepika_edit::EditCommand>, String, u64)>,
    /// stale（要再計算）状態と最終実行時刻
    pub staleness: Staleness,
    /// モデル整合性チェック（診断）の結果一覧。`run_diagnostics` で再構築する。
    pub diagnostics: Vec<Diagnostic>,
    pub(crate) recorded_diagnostics: Option<Vec<Diagnostic>>,
    /// 準備計算（解析前の前処理）の結果。解析前に階の分布・剛域・Ai 分布・
    /// 荷重集計を確認するために保持する。`run_preparation`／
    /// 各解析実行時の `ensure_preparation` で再構築する。
    pub preparation: Option<PreparationResult>,
    prepared_frame_analysis: Option<FramePreparationState>,
    /// 直近の保有水平耐力算定で用いた層別 βu（耐力壁・筋かいの水平耐力比）。
    /// `compute_holding_capacity` が設定する（表示用）。
    pub ds_beta_u_by_story: Vec<f64>,
    pub ds_wall_details: Vec<String>,
    pub(crate) src_holding_sign: sepika_solver::nonlinear::pushover::PushoverSign,
    pub holding_capacity_source: Option<HoldingCapacitySource>,
    /// 架構種別が耐力壁付き／筋かい付きなのに耐力壁・筋かいを検出できず、βu を
    /// 算定できなかったため架構種別別 Ds 表へフォールバックしたか（表示用）。
    pub ds_beta_u_unavailable: bool,
    /// 部材ランク自動判定（`design_rank_auto`）で 1 本も算定できず、選択ランク
    /// （`design_rank`）へフォールバックした層の名前（下階→上階順）。
    /// `compute_holding_capacity` が設定する（表示用）。選択ランク（既定 FA）が
    /// 実状より甘い場合に Ds を過小評価する危険側となるため、設計タブで警告する。
    pub ds_rank_fallback_stories: Vec<String>,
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
            route21_registrations: Vec::new(),
            reference_preparation_revisions: 0,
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
            linear_checkpoint: None,
            checkpoint_stop_step: 0,
            pending_save_recording: None,
            #[cfg(feature = "gui")]
            pending_plate_loss_edit: None,
            staleness: Staleness::default(),
            diagnostics: Vec::new(),
            recorded_diagnostics: None,
            preparation: None,
            prepared_frame_analysis: None,
            ds_beta_u_by_story: Vec::new(),
            ds_wall_details: Vec::new(),
            src_holding_sign: sepika_solver::nonlinear::pushover::PushoverSign::Positive,
            holding_capacity_source: None,
            ds_beta_u_unavailable: false,
            ds_rank_fallback_stories: Vec::new(),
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

/// 画面の状態。
///
/// モデルに紐づくもの（[`UiModelScoped`]）と、モデルをまたいで持ち越すもの
/// （[`UiViewState`]）に分ける。gui フィーチャの有無で分けているのではないため、
/// この構造体自体はフィーチャで囲まない（個々のフィールドの `cfg` は維持する）。
#[derive(Default)]
pub struct UiState {
    /// 現在のモデルに紐づく画面状態。モデルを差し替えると丸ごと破棄される。
    pub scoped: UiModelScoped,
    /// モデルをまたいで持ち越す画面状態。
    pub view: UiViewState,
}

/// 現在のモデルに紐づく画面状態（モデル従属状態）。
///
/// モデルの ID・添字・キャッシュを握るもの（選択・ナビゲータの注目対象・入力途中の
/// ドラフト・詳細ウィンドウの選択部材とそのキャッシュ・作成モードの選択節点）を
/// ここへ置く。[`App::load_model`] が `Default::default()` の代入で丸ごと破棄する。
pub struct UiModelScoped {
    #[cfg(feature = "gui")]
    pub(crate) modeling_analysis: crate::viewer::ModelingAnalysis,
    #[cfg(feature = "gui")]
    pub(crate) src_column_route21: crate::design_view::src_column_route21::Route21Draft,
    #[cfg(feature = "gui")]
    pub(crate) search: search::Search,
    #[cfg(feature = "gui")]
    pub opened_reference: Option<references::TargetReference>,
    #[cfg(feature = "gui")]
    pub reference_snapshot: Option<(String, references::RecordedCalculationInput)>,
    #[cfg(feature = "gui")]
    pub(crate) reference_snapshot_return: Option<workspace::EvidenceReturn>,
    #[cfg(feature = "gui")]
    pub(crate) result_evidence: Option<result_evidence::ResultEvidence>,
    pub selection: GeometrySelection,
    /// 節点座標の編集バッファ（model.nodes に同期）
    pub node_edit: Vec<[String; 3]>,
    /// 節点テーブルのグリッド操作ウィジェット状態（選択・編集モード・フラッシュ等）
    #[cfg(feature = "gui")]
    pub node_grid: crate::grid::GridWidget,
    #[cfg(feature = "gui")]
    pub boundary_node: Option<NodeId>,
    /// 節点追加フォームの入力中座標（境界条件の編集とは別の独立 UI）
    pub node_draft: [String; 3],
    /// 節点追加時に既存節点と同一座標だった場合の追加保留座標。
    /// セットされている間は確認ダイアログを表示し、ユーザの判断を待つ。
    pub pending_duplicate_node_coord: Option<[f64; 3]>,
    /// ナビゲータ（左ペイン）状態
    pub nav: Navigator,
    /// 材料IDの挿入・削除を反映したUndo revision。セルドラフトを別材料へ引き継がない。
    #[cfg(feature = "gui")]
    pub material_id_revision: u64,
    /// 荷重ケース名称の編集中入力。モデル切替時に破棄する。
    #[cfg(feature = "gui")]
    pub(crate) load_case_name_draft: Option<crate::tables::loads::LoadCaseNameDraft>,
    /// モデル切替後、材料表の一時入力だけを初回描画で破棄する。
    #[cfg(feature = "gui")]
    pub reset_material_inputs: bool,
    /// MN 相関曲面ビューの状態（断面選択・材料強度・表示切替・カメラ等）
    #[cfg(feature = "gui")]
    pub mn_view: crate::mn_view::MnViewState,
    /// ヒンジ図でクリック選択された部材（ヒンジ詳細ウィンドウの表示対象。
    /// `None` はウィンドウ非表示）。
    #[cfg(feature = "gui")]
    pub hinge_detail_elem: Option<sepika_core::ids::ElemId>,
    /// ヒンジ詳細ウィンドウの表示ビューキャッシュ（断面のファイバー分割・曲面構築は
    /// 数十msかかりうるため、選択部材・表示ステップ・モデル編集のフィンガープリントが
    /// 一致する限り `HingeView` を再生成しない）。
    #[cfg(feature = "gui")]
    pub hinge_view_cache: Option<crate::viewer::hinge::HingeViewCache>,
    #[cfg(feature = "gui")]
    pub hinge_detail_source: Option<(usize, SeismicDir)>,
    /// 時刻歴モードでクリック選択された部材（履歴・検定ウィンドウの表示対象。
    /// `None` はウィンドウ非表示）。
    #[cfg(feature = "gui")]
    pub th_detail_elem: Option<sepika_core::ids::ElemId>,
    /// 時刻歴詳細ウィンドウの零長の節点ばねN-δ ループで選択中の成分
    /// （中-2）。`(部材, 成分)` を保持し、`th_detail_elem` と部材が一致しない場合は
    /// 既定の軸方向へ戻す。`None` は未選択。
    #[cfg(feature = "gui")]
    pub th_detail_axial_component: Option<(
        sepika_core::ids::ElemId,
        crate::viewer::th_detail::AxialComponent,
    )>,
    /// 時刻歴応答データ（描画用）
    #[cfg(feature = "gui")]
    pub time_history_data: crate::time_history_view::TimeHistoryData,
    /// 断面作成UI のドラフト（UI-3）
    #[cfg(feature = "gui")]
    pub section_draft: crate::section_editor::SectionEditorDraft,
    /// 断面カタログ選択UI のドラフト（Shape→Family→Name）
    #[cfg(feature = "gui")]
    pub catalog_draft: crate::section_editor::CatalogDraft,
    /// 断面タブ「制振要素」パネルのドラフト状態（`AddDamperDef`/`UpdateDamperDef` 用）
    #[cfg(feature = "gui")]
    pub damper_def_draft: crate::damper_def_editor::DamperDefDraft,
    /// ビューアの梁作成モード（ON 中はクリックで節点を選び 2 点で梁を作る）
    #[cfg(feature = "gui")]
    pub beam_draw_mode: bool,
    #[cfg(feature = "gui")]
    pub draw_section_assignment: Option<panels::draw_tools::PendingSectionAssignment>,
    /// 梁作成モードで選択済みの始点節点（2 点目で梁を生成しリセット）
    #[cfg(feature = "gui")]
    pub beam_draw_first: Option<crate::viewer::space_grid::SnapPoint>,
    /// ビューアの壁作成モード（ON 中はクリックで壁版割当領域を選ぶ）
    #[cfg(feature = "gui")]
    pub wall_draw_mode: bool,
    /// ビューアのスラブ作成モード（ON 中はクリックで床板割当領域を選ぶ）。
    #[cfg(feature = "gui")]
    pub slab_draw_mode: bool,
    /// 3D ビューでクリックした割当領域（床板・壁版の割当ダイアログの対象）。
    /// ダイアログを閉じると `None`。
    #[cfg(feature = "gui")]
    pub region_assign_dialog: Option<RegionAssignTarget>,
    /// 荷重の追加・編集モーダルの状態（開いていなければ `None`）。
    /// ナビゲータの荷重ツリーから開く。対象を 3D で選ぶ間はモーダルを閉じるため、
    /// 入力内容はここに保持され続ける（`crate::load_editor`）。
    #[cfg(feature = "gui")]
    pub load_editor: Option<crate::load_editor::LoadEditor>,
    /// 解析パネル「静的解析」で選択中の単体実行の対象（荷重ケース／荷重組合せ）。
    /// `None` は未選択（荷重ケースの先頭を既定として扱う）。
    #[cfg(feature = "gui")]
    pub analysis_target: Option<StaticTarget>,
    /// 荷重タブ「荷重組合せ」自動生成 UI のドラフト状態
    #[cfg(feature = "gui")]
    pub combo_draft: ComboDraft,
    /// モデルタブ「スラブ」追加フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub slab_draft: crate::tables::slabs::SlabDraft,
    /// 床タブ・壁版タブ「二次部材」配置フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub secondary_draft: crate::tables::secondary::SecondaryMemberDraft,
    /// 3D で選択した作業範囲（親の床領域・壁領域）。`None` は未選択。
    #[cfg(feature = "gui")]
    pub work_scope: Option<WorkScope>,
    /// ビューアの小梁配置モード（ON 中は床領域を選び、支持部材を 2 点クリック）
    #[cfg(feature = "gui")]
    pub beam_place_mode: bool,
    /// ビューアの間柱配置モード（ON 中は壁領域を選び、支持部材を 2 点クリック）
    #[cfg(feature = "gui")]
    pub post_place_mode: bool,
    /// 配置モードで 1 点目に選んだ支持部材アンカー（2 点目で配置してリセット）
    #[cfg(feature = "gui")]
    pub member_place_first: Option<sepika_core::model::SecondaryMemberAnchor>,
    /// 階の追加フォームの入力 `(階名, 階レベル [mm])`。
    #[cfg(feature = "gui")]
    pub new_story_draft: (String, f64, f64),
    /// 階への複製ダイアログ（`① 準備計算 > 階の定義 > ⧉`）の入力状態。
    /// 差し替え前のモデルの階を指したままにすると別の階へ配ってしまうため、
    /// モデル差し替えでは選択ごと閉じる。
    #[cfg(feature = "gui")]
    pub story_copy: crate::story_copy_view::StoryCopyState,
    /// 解析タブ「階の定義」表で確定した編集コマンドの適用待ちキュー。
    ///
    /// 階の削除・標高変更（`DeleteStory` / `SetStoryLevel`）は `StoryId` の
    /// 繰り上げ・並べ替えを伴うため、モデルへの反映は 1 フレーム 1 コマンドに
    /// 限定する。同一フレームで複数セルの編集が確定した場合も、このキューへ
    /// 残し、以降のフレームで 1 コマンドずつ確実に適用する（破棄しない）。
    /// 新規作成・読込時は `reset_gui_state` で空にする（永続化しない）。
    #[cfg(feature = "gui")]
    pub pending_story_cmds: std::collections::VecDeque<Box<dyn sepika_edit::EditCommand>>,
    /// モデルタブ「壁版」フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub wall_plate_draft: crate::tables::wall_plates::WallPlateDraft,
    /// モデルタブ「通り芯」の通り名編集のドラフト状態
    #[cfg(feature = "gui")]
    pub axis_name_draft: crate::tables::axes::AxisNameDraft,
    /// 荷重タブ「荷重計算条件」フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub load_cfg_draft: crate::tables::load_cfg::LoadCfgDraft,
    /// モデルタブ「部材付帯情報」フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub member_detail_draft: crate::tables::member_details::MemberDetailDraft,
    /// モデルタブ「S造検定属性」フォームのドラフト状態
    #[cfg(feature = "gui")]
    pub steel_attr_draft: crate::tables::steel_attrs::SteelAttrDraft,
    #[cfg(feature = "gui")]
    pub(crate) src_joint_hoop_draft: Option<crate::tables::src_joint_hoops::Draft>,
}

impl Default for UiModelScoped {
    fn default() -> Self {
        Self {
            #[cfg(feature = "gui")]
            modeling_analysis: Default::default(),
            #[cfg(feature = "gui")]
            search: Default::default(),
            #[cfg(feature = "gui")]
            opened_reference: None,
            #[cfg(feature = "gui")]
            reference_snapshot: None,
            #[cfg(feature = "gui")]
            reference_snapshot_return: None,
            #[cfg(feature = "gui")]
            result_evidence: None,
            #[cfg(feature = "gui")]
            src_column_route21: Default::default(),
            selection: GeometrySelection::default(),
            node_edit: Vec::new(),
            #[cfg(feature = "gui")]
            node_grid: crate::grid::GridWidget::new(),
            #[cfg(feature = "gui")]
            boundary_node: None,
            node_draft: ["0".to_string(), "0".to_string(), "0".to_string()],
            pending_duplicate_node_coord: None,
            nav: Navigator::default(),
            #[cfg(feature = "gui")]
            material_id_revision: 0,
            #[cfg(feature = "gui")]
            load_case_name_draft: None,
            #[cfg(feature = "gui")]
            reset_material_inputs: true,
            #[cfg(feature = "gui")]
            mn_view: crate::mn_view::MnViewState::default(),
            #[cfg(feature = "gui")]
            hinge_detail_elem: None,
            #[cfg(feature = "gui")]
            hinge_view_cache: None,
            #[cfg(feature = "gui")]
            hinge_detail_source: None,
            #[cfg(feature = "gui")]
            th_detail_elem: None,
            #[cfg(feature = "gui")]
            th_detail_axial_component: None,
            #[cfg(feature = "gui")]
            time_history_data: crate::time_history_view::TimeHistoryData::default(),
            #[cfg(feature = "gui")]
            section_draft: crate::section_editor::SectionEditorDraft::default(),
            #[cfg(feature = "gui")]
            catalog_draft: crate::section_editor::CatalogDraft::default(),
            #[cfg(feature = "gui")]
            damper_def_draft: crate::damper_def_editor::DamperDefDraft::default(),
            #[cfg(feature = "gui")]
            beam_draw_mode: false,
            #[cfg(feature = "gui")]
            draw_section_assignment: None,
            #[cfg(feature = "gui")]
            beam_draw_first: None,
            #[cfg(feature = "gui")]
            wall_draw_mode: false,
            #[cfg(feature = "gui")]
            slab_draw_mode: false,
            #[cfg(feature = "gui")]
            region_assign_dialog: None,
            #[cfg(feature = "gui")]
            load_editor: None,
            #[cfg(feature = "gui")]
            analysis_target: None,
            #[cfg(feature = "gui")]
            combo_draft: ComboDraft::default(),
            #[cfg(feature = "gui")]
            slab_draft: crate::tables::slabs::SlabDraft::default(),
            #[cfg(feature = "gui")]
            secondary_draft: crate::tables::secondary::SecondaryMemberDraft::default(),
            #[cfg(feature = "gui")]
            work_scope: None,
            #[cfg(feature = "gui")]
            beam_place_mode: false,
            #[cfg(feature = "gui")]
            post_place_mode: false,
            #[cfg(feature = "gui")]
            member_place_first: None,
            #[cfg(feature = "gui")]
            new_story_draft: (String::new(), 0.0, 0.0),
            #[cfg(feature = "gui")]
            story_copy: crate::story_copy_view::StoryCopyState::default(),
            #[cfg(feature = "gui")]
            pending_story_cmds: std::collections::VecDeque::new(),
            #[cfg(feature = "gui")]
            wall_plate_draft: crate::tables::wall_plates::WallPlateDraft::default(),
            #[cfg(feature = "gui")]
            axis_name_draft: crate::tables::axes::AxisNameDraft::default(),
            #[cfg(feature = "gui")]
            load_cfg_draft: crate::tables::load_cfg::LoadCfgDraft::default(),
            #[cfg(feature = "gui")]
            member_detail_draft: crate::tables::member_details::MemberDetailDraft::default(),
            #[cfg(feature = "gui")]
            steel_attr_draft: crate::tables::steel_attrs::SteelAttrDraft::default(),
            #[cfg(feature = "gui")]
            src_joint_hoop_draft: None,
        }
    }
}

/// モデルをまたいで持ち越す画面状態。
///
/// 利用者の作業環境（ドックの開閉と表示パネル・工程タブ・カメラ・配色・表示トグル）と、
/// モデルに紐づかない入力状態（架構作成ウィザード・波形ライブラリへの登録確認）。
/// モデルを差し替えてもこれらは保つ（差し替えのたびにドック配置やカメラが初期化されると
/// 作業にならないため）。
pub struct UiViewState {
    #[cfg(feature = "gui")]
    pub workspace: workspace::Workspace,
    #[cfg(feature = "gui")]
    pub viewport: crate::viewer::ViewportState,
    pub active_tab: Tab,
    /// モデルタブ内のサブタブ
    pub model_tab: ModelTab,
    /// 左ドック（ナビゲータ／編集パネル）の表示状態
    #[cfg(feature = "gui")]
    pub left_dock_open: bool,
    /// 左ドックの表示パネル（ナビゲータ／作成パレット）
    #[cfg(feature = "gui")]
    pub left_panel: LeftPanel,
    /// 右ドック（インスペクタ／準備計算／解析）の表示状態
    #[cfg(feature = "gui")]
    pub right_dock_open: bool,
    /// 右ドックの表示パネル（インスペクタ／準備計算／解析）
    #[cfg(feature = "gui")]
    pub right_panel: RightPanel,
    /// 下ドック（ログ／編集テーブル）の表示状態。既定で開き、イベントログを
    /// 起動直後から見えるようにする（処理の経過が常時追える Zed のターミナル相当）。
    #[cfg(feature = "gui")]
    pub bottom_dock_open: bool,
    /// 下ドックの表示タブ（ログ／モデル編集／荷重編集）
    #[cfg(feature = "gui")]
    pub bottom_tab: BottomTab,
    /// 結果タブ内の表示切替（3D / 時刻歴）
    #[cfg(feature = "gui")]
    pub results_view: ResultsView,
    /// 設計タブ内の表示切替（検定表 / MN相関曲面）
    #[cfg(feature = "gui")]
    pub design_view: DesignView,
    /// ヒンジ詳細ウィンドウの N-M 相関図（3D ワイヤーフレーム）用カメラ状態
    /// （`viewer::CameraState` を再利用し、断面詳細ビューと同じ操作感にする）。
    #[cfg(feature = "gui")]
    pub hinge_mn_camera: crate::viewer::CameraState,
    /// 時刻歴詳細ウィンドウの梁・柱ループで表示する曲げ軸（true=強軸Mz／false=弱軸My）。
    #[cfg(feature = "gui")]
    pub th_detail_axis_z: bool,
    /// 時刻歴グラフの表示項目選択
    #[cfg(feature = "gui")]
    pub time_history_source: crate::time_history_view::TimeHistorySource,
    /// 時刻歴結果タブの表示モード（時刻歴波形／層応答分布）
    #[cfg(feature = "gui")]
    pub time_history_view_mode: crate::time_history_view::TimeHistoryViewMode,
    /// 層応答分布グラフの表示項目選択
    #[cfg(feature = "gui")]
    pub story_response_kind: crate::story_response::StoryResponseKind,
    /// 層応答分布グラフの方向選択（記録済みの X・Y いずれか）
    #[cfg(feature = "gui")]
    pub story_response_dir: crate::story_response::StoryRespDir,
    /// 「🌊 波形を保存…」で選んだファイルが波形ライブラリに同名で既に存在し、
    /// 上書き確認ダイアログの表示待ちであることを示す（パスは登録元）。
    #[cfg(feature = "gui")]
    pub pending_wave_register: Option<std::path::PathBuf>,
    /// 架構作成ウィザード（`ファイル > 新規（架構ウィザード）…`）の入力状態。
    #[cfg(feature = "gui")]
    pub frame_wizard: crate::frame_wizard::FrameWizardState,
    /// 設計タブ「数量積算」ビューの状態（集計単位の切替）
    #[cfg(feature = "gui")]
    pub quantity_view: crate::quantity_view::QuantityViewState,
    /// 下ドック「準備計算」タブの状態（表示切替）
    #[cfg(feature = "gui")]
    pub prep_view: crate::prep_view::PrepViewState,
}

impl Default for UiViewState {
    fn default() -> Self {
        Self {
            #[cfg(feature = "gui")]
            viewport: crate::viewer::ViewportState::default(),
            #[cfg(feature = "gui")]
            workspace: workspace::Workspace::default(),
            active_tab: Tab::Model,
            model_tab: ModelTab::default(),
            #[cfg(feature = "gui")]
            left_dock_open: true,
            #[cfg(feature = "gui")]
            left_panel: LeftPanel::default(),
            #[cfg(feature = "gui")]
            right_dock_open: true,
            #[cfg(feature = "gui")]
            right_panel: RightPanel::default(),
            #[cfg(feature = "gui")]
            bottom_dock_open: true,
            #[cfg(feature = "gui")]
            bottom_tab: BottomTab::default(),
            #[cfg(feature = "gui")]
            results_view: ResultsView::default(),
            #[cfg(feature = "gui")]
            design_view: DesignView::default(),
            #[cfg(feature = "gui")]
            hinge_mn_camera: crate::viewer::CameraState::default(),
            #[cfg(feature = "gui")]
            th_detail_axis_z: true,
            #[cfg(feature = "gui")]
            time_history_source: crate::time_history_view::TimeHistorySource::default(),
            #[cfg(feature = "gui")]
            time_history_view_mode: crate::time_history_view::TimeHistoryViewMode::default(),
            #[cfg(feature = "gui")]
            story_response_kind: crate::story_response::StoryResponseKind::default(),
            #[cfg(feature = "gui")]
            story_response_dir: crate::story_response::StoryRespDir::default(),
            #[cfg(feature = "gui")]
            pending_wave_register: None,
            #[cfg(feature = "gui")]
            frame_wizard: crate::frame_wizard::FrameWizardState::default(),
            #[cfg(feature = "gui")]
            quantity_view: crate::quantity_view::QuantityViewState::default(),
            #[cfg(feature = "gui")]
            prep_view: crate::prep_view::PrepViewState::default(),
        }
    }
}

/// 荷重組合せ自動生成 UI のドラフト（GUI 専用）。DL/LL は必須、地震X/Y・積雪は任意。
#[cfg(feature = "gui")]
#[derive(Clone, Debug, Default)]
pub struct ComboDraft {
    pub dl: Option<LoadCaseId>,
    pub ll: Option<LoadCaseId>,
    pub seismic_x: Option<LoadCaseId>,
    pub seismic_y: Option<LoadCaseId>,
    pub snow: Option<LoadCaseId>,
}

/// 日本語フォントを egui に登録する（UI のラベルが豆腐□にならないように）。
///
/// egui の既定フォント（Ubuntu/Hack）は日本語グリフを持たないため、
/// OS のシステムフォントから日本語対応フォントを探して読み込む。
/// 見つからない場合は何もしない（英数字は既定フォントで表示される）。
#[cfg(feature = "gui")]
pub fn install_japanese_fonts(ctx: &egui::Context) {
    const CANDIDATES: &[&str] = &[
        "C:/Windows/Fonts/meiryo.ttc",
        "C:/Windows/Fonts/YuGothR.ttc",
        "C:/Windows/Fonts/YuGothM.ttc",
        "C:/Windows/Fonts/msgothic.ttc",
        "/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc",
        "/System/Library/Fonts/Hiragino Sans GB.ttc",
        "/Library/Fonts/Osaka.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf",
        "/usr/share/fonts/truetype/vlgothic/VL-Gothic-Regular.ttf",
    ];

    let Some((path, bytes)) = CANDIDATES
        .iter()
        .find_map(|p| std::fs::read(p).ok().map(|b| (*p, b)))
    else {
        eprintln!(
            "[warn] 日本語フォントが見つかりませんでした。UI が文字化けする可能性があります。"
        );
        return;
    };

    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(
        "jp".to_owned(),
        std::sync::Arc::new(egui::FontData::from_owned(bytes)),
    );
    if let Some(family) = fonts.families.get_mut(&egui::FontFamily::Proportional) {
        family.insert(0, "jp".to_owned());
    }
    if let Some(family) = fonts.families.get_mut(&egui::FontFamily::Monospace) {
        family.push("jp".to_owned());
    }
    ctx.set_fonts(fonts);
    eprintln!("[info] 日本語フォントを読み込みました: {path}");
}

/// 標準荷重ケース名（DL・LL(架構用)・LL(地震用)・EX・EY・WX・WY）。
/// `sepika_core::model` の定数を単一ソースオブトゥルースとして再公開する。
///
/// - `DL_CASE_NAME`: `sync_gravity_load_cases_action` がスラブの固定荷重
///   （仕上げ等）の分配と躯体自重（柱梁・壁・ダンパー・フレーム外雑壁・二次部材）を
///   合算して同期する。
/// - `LL_FRAME_CASE_NAME`: スラブ用途（`SlabUsage`）から令別表第1 の
///   骨組用積載を分配する（長期骨組解析用。令85条1項）。
/// - `LL_SEISMIC_CASE_NAME`（kind=LiveSeismic）: スラブ用途から令別表第1 の
///   **地震用**積載を分配する。地震用重量の集計
///   （`gravity_cases_for_seismic_weight` が LiveSeismic を優先採用）に
///   用いる（令85条1項・令88条）。
/// - `EX_CASE_NAME`/`EY_CASE_NAME`（kind=Seismic）:
///   `sync_seismic_load_cases_action` が階定義から Ai 分布の水平力を同期する。
pub use sepika_core::model::{
    DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME, LL_FRAME_CASE_NAME, LL_SEISMIC_CASE_NAME,
};

use sepika_core::geom::is_vertical_pair;

/// 柱要素ごとの「支持する床数」と「積載荷重低減率」（令85条2項）を一覧する。
///
/// `Model.load_cfg.live_load_reduction == true` のときに UI 側で参考表示する
/// ための集計ヘルパー（`sepika_load::live_load::{floors_supported_by_column,
/// column_live_load_reduction}` を薄くラップする）。**断面検定の長期軸力への
/// 実適用はまだ行っていない**（解析パイプラインへの侵襲が大きいため残課題。
/// 本関数は表示用の集計のみを提供する）。
///
/// 現在の割当断面が柱用途で、両端節点の水平距離が 1 mm 未満の曲げ線材を表示する。
/// 所属階が未設定なら支持床数は 0。
pub fn column_live_load_factors(model: &sepika_core::model::Model) -> Vec<(ElemId, usize, f64)> {
    use sepika_core::model::{ElementKind, FrameSectionUse};

    let node_story: Vec<Option<sepika_core::ids::StoryId>> =
        model.nodes.iter().map(|n| n.story).collect();

    model
        .elements
        .iter()
        .filter(|e| {
            e.kind == ElementKind::Beam
                && model.element_section(e).and_then(|s| s.frame_use)
                    == Some(FrameSectionUse::Column)
                && e.nodes.len() >= 2
        })
        .filter_map(|e| {
            let ni = e.nodes[0].index();
            let nj = e.nodes[1].index();
            if ni >= model.nodes.len() || nj >= model.nodes.len() {
                return None;
            }
            if !is_vertical_pair(model.nodes[ni].coord, model.nodes[nj].coord) {
                return None;
            }
            let floors = sepika_load::live_load::floors_supported_by_column(model, e, &node_story);
            let factor = sepika_load::live_load::column_live_load_reduction(floors);
            Some((e.id, floors, factor))
        })
        .collect()
}

/// 波形 CSV/テキストの内容を解析する（ヘッドレステスト可能な純粋関数）。
///
/// - `ThDir::X` / `ThDir::Y`: 1 行 1 値（カンマ区切りなら最後の列）を加速度(gal)として
///   読む。数値化できない行は無視する。戻り値の第 2 要素は常に `None`。
/// - `ThDir::Xy`: 1 行をカンマ区切り 2 列（1 列目 X、2 列目 Y、ともに gal）として読む。
///   2 列に満たない行があればエラーを返す（「X+Y には2列のCSVが必要です」）。
///   数値化できない行（ヘッダ等）は無視する。
///
/// いずれも gal → mm/s²（内部単位系）へ ×10 で変換して返す。
/// 有効なデータ点が 2 点未満の場合はエラーを返す。
///
/// 呼び出し元（`run_time_history_from_csv`）は GUI 専用のため、非 GUI ビルドでは
/// テストからのみ使用される（`cfg(any(test, feature = "gui"))` で dead_code 警告を回避）。
#[cfg(any(test, feature = "gui"))]
fn parse_wave_csv(content: &str, dir: ThDir) -> Result<(Vec<f64>, Option<Vec<f64>>), String> {
    match dir {
        ThDir::X | ThDir::Y => {
            let accel: Vec<f64> = content
                .lines()
                .filter_map(|l| {
                    let field = l.split(',').next_back()?.trim();
                    field.parse::<f64>().ok()
                })
                .map(|gal| gal * 10.0)
                .collect();
            if accel.len() < 2 {
                return Err(
                    "波形データが読み取れませんでした（数値が 2 点未満）。1 行 1 値の CSV を指定してください。"
                        .to_string(),
                );
            }
            Ok((accel, None))
        }
        ThDir::Xy => {
            let mut xs = Vec::new();
            let mut ys = Vec::new();
            for line in content.lines() {
                let line = line.trim();
                if line.is_empty() {
                    continue;
                }
                let mut fields = line.split(',');
                let (Some(x), Some(y)) = (fields.next(), fields.next()) else {
                    return Err("X+Y には2列のCSVが必要です".to_string());
                };
                let (Ok(x), Ok(y)) = (x.trim().parse::<f64>(), y.trim().parse::<f64>()) else {
                    continue;
                };
                xs.push(x * 10.0);
                ys.push(y * 10.0);
            }
            if xs.len() < 2 {
                return Err(
                    "波形データが読み取れませんでした（数値が 2 点未満）。X+Y には2列のCSVが必要です。"
                        .to_string(),
                );
            }
            Ok((xs, Some(ys)))
        }
    }
}

/// 波形 CSV の内容から `GroundMotion` を組み立てる（`cfg.th_dir`・`cfg.th_dt` を使用）。
///
/// 失敗を利用者へ通知して `None` を返す薄い包み [`App::ground_motion_or_report`]
/// を通して使う。ファイル選択・波形ライブラリからの実行・質点系の 3 経路が共有する。
#[cfg(feature = "gui")]
pub(crate) fn ground_motion_from_wave_content(
    cfg: &AnalysisSettings,
    content: &str,
) -> Result<sepika_solver::dynamic::timehistory::GroundMotion, String> {
    let (col1, col2) = parse_wave_csv(content, cfg.th_dir)?;
    Ok(match cfg.th_dir {
        ThDir::X | ThDir::Y => sepika_job::build_ground_motion(cfg.th_dt, cfg.th_dir, col1),
        ThDir::Xy => sepika_solver::dynamic::timehistory::GroundMotion {
            dt: cfg.th_dt,
            accel_x: col1,
            accel_y: col2,
            accel_theta: None,
        },
    })
}

/// 壁要素の側柱（壁と**両端の**節点を共有する鉛直線材）に SRC 造の柱があるか。
///
/// SRC 耐震壁（部材種別 WA/WC の判定対象）かどうかの判定に用いる。壁自体の
/// 断面は RC 壁（`RcWall`）のままモデル化されるため、壁の構造種別は側柱の
/// 構造種別（`member_structure_kind`）から推定する。
///
/// 側柱は柱頭・柱脚の双方が壁の隅節点に一致するため、**両端**の共有を課す。
/// 片側 1 節点の共有まで許すと、壁上辺の隅節点から立ち上がる上階の柱にも
/// 反応し、SRC 階→RC 階の切替部で RC 側の耐震壁を SRC 壁と誤判定する。
/// 鉛直判定は側柱ピン化（`side_column`）と同じ 45° 余弦基準。
fn wall_has_src_boundary_column(
    wall: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
) -> bool {
    use sepika_core::model::ElementKind;
    use sepika_core::structure_kind::{member_structure_kind, StructureKind};
    let wall_nodes: std::collections::HashSet<sepika_core::ids::NodeId> =
        wall.nodes.iter().copied().collect();
    model.elements.iter().any(|e| {
        if e.id == wall.id
            || !matches!(e.kind, ElementKind::Beam)
            || e.nodes.len() < 2
            || !e.nodes.iter().take(2).all(|n| wall_nodes.contains(n))
        {
            return false;
        }
        let (Some(a), Some(b)) = (
            model.nodes.get(e.nodes[0].index()),
            model.nodes.get(e.nodes[1].index()),
        ) else {
            return false;
        };
        sepika_core::geom::is_vertical_axis(a.coord, b.coord)
            && member_structure_kind(model, e) == StructureKind::Src
    })
}

/// 幅厚比ランク表の行（柱／梁）を部材から選ぶ。柱以外（梁・ブレース）は梁の行を用いる。
pub(crate) fn steel_member_use_of(
    elem: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
) -> sepika_design_jp::secondary::width_thickness::SteelMemberUse {
    use sepika_design_jp::secondary::width_thickness::SteelMemberUse;
    if matches!(
        elem.kind,
        sepika_core::model::ElementKind::Wall | sepika_core::model::ElementKind::PanelZone
    ) {
        return SteelMemberUse::Beam;
    }
    match sepika_design_jp::MemberKind::of_element(elem, model) {
        sepika_design_jp::MemberKind::Column => SteelMemberUse::Column,
        _ => SteelMemberUse::Beam,
    }
}

/// 鋼断面の幅厚比から部材ランク（FA〜FD）を判定する。
///
/// 構造規定の幅厚比表（部材種別×断面×部位×鋼種級。
/// [`sepika_design_jp::secondary::width_thickness::s_member_rank_by_kihon`]）に
/// よる判定のみを行い、表の対象外形状（溝形・T形・山形・円形鋼管以外の
/// 幅厚比非対象断面等）は `None`（未判定。層は選択ランクへフォールバック）と
/// する。表に規範的根拠のない形状へ仮のしきい値で自動ランクを付けると、
/// 根拠のない値が Ds を決めてしまうため、未判定として手動選択に委ねる。
///
/// 保有水平耐力の Ds 算定（`compute_holding_capacity`）と準備計算の表示
/// （`build_prep_width_thickness`）が同一の判定を用いるための共通関数。
pub(crate) fn steel_width_thickness_rank(
    shape: &sepika_core::section_shape::SectionShape,
    member_use: sepika_design_jp::secondary::width_thickness::SteelMemberUse,
    material_name: &str,
) -> Option<sepika_design_jp::secondary::holding_capacity::MemberRank> {
    sepika_design_jp::secondary::width_thickness::s_member_rank_by_kihon(
        shape,
        member_use,
        material_name,
    )
}

pub mod references;
#[cfg(feature = "gui")]
pub mod result_evidence;
mod result_validity;
pub(crate) mod src_column_route21;
#[cfg(test)]
mod src_column_route21_tests;
pub mod study;
pub use result_validity::HoldingCapacitySource;
pub(crate) use result_validity::ResultInputKey;
#[cfg(feature = "gui")]
pub(crate) use result_validity::{check_is_unrated, checked_ratio};
pub(crate) use result_validity::{
    displayed_wall_checks, displayed_wall_summary, evaluate_check, INVALID_CHECK_COMPONENTS,
};
mod actions;
pub(crate) use actions::design::src_holding;
pub mod node_grid;
#[cfg(test)]
mod node_grid_tests;
mod preparation;

pub use preparation::*;

#[cfg(feature = "gui")]
mod nav_loads;
#[cfg(any(test, feature = "gui"))]
mod nav_model;
#[cfg(any(test, feature = "gui"))]
mod nav_results;
#[cfg(feature = "gui")]
mod nav_vibration;
#[cfg(feature = "gui")]
pub(crate) mod panels;
#[cfg(feature = "gui")]
mod search;
pub(crate) mod vibration;
#[cfg(feature = "gui")]
mod workspace;

/// 保存（Windows/Linux: Ctrl+S、macOS: ⌘S）。
#[cfg(feature = "gui")]
pub(crate) const SHORTCUT_SAVE: egui::KeyboardShortcut =
    egui::KeyboardShortcut::new(egui::Modifiers::COMMAND, egui::Key::S);

/// 名前を付けて保存（Windows/Linux: Ctrl+Shift+S、macOS: ⇧⌘S）。
#[cfg(feature = "gui")]
pub(crate) const SHORTCUT_SAVE_AS: egui::KeyboardShortcut = egui::KeyboardShortcut::new(
    egui::Modifiers::COMMAND.plus(egui::Modifiers::SHIFT),
    egui::Key::S,
);

#[cfg(feature = "gui")]
impl App {
    fn file_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button("ファイル", |ui| {
            if ui.button("📄 新規").clicked() {
                self.load_model(sepika_core::model::Model::with_default_load_cases());
                ui.close();
            }
            if ui.button("📐 新規（架構ウィザード）…").clicked() {
                self.ui.view.frame_wizard.open = true;
                ui.close();
            }
            if ui.button("🏠 サンプル(門型ラーメン)").clicked() {
                self.load_model(crate::sample::portal_frame());
                ui.close();
            }
            ui.separator();
            if ui.button("📂 開く…").clicked() {
                self.open_project_dialog();
                ui.close();
            }
            let save_btn = egui::Button::new("💾 保存")
                .shortcut_text(ui.ctx().format_shortcut(&SHORTCUT_SAVE));
            if ui.add(save_btn).clicked() {
                self.save_project_dialog(false);
                ui.close();
            }
            let save_as_btn = egui::Button::new("💾 名前を付けて保存…")
                .shortcut_text(ui.ctx().format_shortcut(&SHORTCUT_SAVE_AS));
            if ui.add(save_as_btn).clicked() {
                self.save_project_dialog(true);
                ui.close();
            }
            ui.separator();
            if ui
                .button("🌊 波形を保存…")
                .on_hover_text(
                    "時刻歴応答解析の入力波形（CSV）を波形ライブラリへコピーします。\
                     プロジェクトをまたいで使い回せます（.ovika には波形の実体は含まれません）",
                )
                .clicked()
            {
                self.register_wave_to_library_dialog();
                ui.close();
            }
        });
    }
}

#[cfg(feature = "gui")]
impl eframe::App for App {
    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        crate::theme::UI_BACKGROUND.to_normalized_gamma_f32()
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.app_ui(ui);
    }
}

#[cfg(feature = "gui")]
impl App {
    fn app_ui(&mut self, ui: &mut egui::Ui) {
        if self.studies.running.is_some() {
            self.poll_study_calculation();
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
        if std::mem::take(&mut self.ui.scoped.search.resume_input) {
            if let Some(focus) = self.ui.scoped.search.previous_focus.take() {
                ui.ctx().memory_mut(|memory| memory.request_focus(focus));
            }
            crate::grid::retain_editing_for_layout(ui.ctx());
        }
        if ui
            .ctx()
            .input_mut(|input| input.consume_shortcut(&search::SHORTCUT_SEARCH))
            && !self.ui.scoped.search.open
        {
            self.open_search(ui);
        }
        if self.ui.scoped.search.open {
            if self.core.scoped.job.is_some() {
                self.poll_job();
                ui.ctx()
                    .request_repaint_after(std::time::Duration::from_millis(100));
            }
            self.search_ui(ui);
            return;
        }
        self.ui.view.workspace.compact = ui.max_rect().width() < 1100.0;
        self.apply_pending_story_command();
        if self.core.scoped.job.is_some() {
            self.poll_job();
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }

        if !(self.ui.view.left_dock_open && self.ui.view.left_panel == LeftPanel::DrawTools) {
            self.reset_draw_modes();
        }

        if ui
            .ctx()
            .input_mut(|i| i.consume_shortcut(&SHORTCUT_SAVE_AS))
        {
            self.save_project_dialog(true);
        } else if ui.ctx().input_mut(|i| i.consume_shortcut(&SHORTCUT_SAVE)) {
            self.save_project_dialog(false);
        }

        crate::frame_wizard::frame_wizard_window(ui.ctx(), self);
        crate::story_copy_view::story_copy_window(ui.ctx(), self);
        self.region_assign_window(ui.ctx());
        self.reference_snapshot_window(ui.ctx());
        self.study_window(ui.ctx());
        self.study_comparison_window(ui.ctx());
        self.result_evidence_window(ui.ctx());

        if self.core.scoped.pending_save_recording.is_some() {
            let mut choice: Option<bool> = None;
            let mut do_cancel = false;
            let mut open = true;
            let window = egui::Window::new("保存サイズの確認")
                .title_bar(true)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .open(&mut open)
                .show(ui.ctx(), |ui| {
                    if let Some((_, size_mb)) = &self.core.scoped.pending_save_recording {
                        ui.label(format!(
                            "解析結果のサイズが約 {} MB あります（時刻歴の詳細記録を含む）。",
                            size_mb
                        ));
                    }
                    ui.label("時刻歴の詳細記録（3D アニメーション・部材履歴ループ用）を保存に含めますか？");
                    ui.label("除外しても層応答・ピーク値等の集計結果は保存され、詳細記録は再解析で復元できます。");
                    ui.horizontal(|ui| {
                        if ui.button("含めて保存").clicked() {
                            choice = Some(true);
                        }
                        if ui.button("除外して保存").clicked() {
                            choice = Some(false);
                        }
                        if ui.button("キャンセル").clicked() {
                            do_cancel = true;
                        }
                    });
                });
            if let Some(window) = window {
                crate::theme::window_outline(&window.response);
            }
            if !open || do_cancel {
                self.resolve_pending_save_recording(None);
            } else if choice.is_some() {
                self.resolve_pending_save_recording(choice);
            }
        }

        if self.ui.view.pending_wave_register.is_some() {
            let mut do_confirm = false;
            let mut do_cancel = false;
            let mut open = true;
            let file_name = self
                .ui
                .view
                .pending_wave_register
                .as_ref()
                .and_then(|p| p.file_name())
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_default();
            let window = egui::Window::new("波形ライブラリの上書き確認")
                .title_bar(true)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .open(&mut open)
                .show(ui.ctx(), |ui| {
                    ui.label(format!(
                        "波形ライブラリに同名の波形「{file_name}」が既にあります。上書きしますか？"
                    ));
                    ui.horizontal(|ui| {
                        if ui.button("上書きする").clicked() {
                            do_confirm = true;
                        }
                        if ui.button("キャンセル").clicked() {
                            do_cancel = true;
                        }
                    });
                });
            if let Some(window) = window {
                crate::theme::window_outline(&window.response);
            }
            if !open || do_cancel {
                self.cancel_register_wave();
            } else if do_confirm {
                self.confirm_register_wave();
            }
        }

        if self.core.scoped.pending_plate_loss_edit.is_some() {
            let mut choice = None;
            let window = egui::Window::new("境界変更で旧版を取り除きます")
                .collapsible(false).resizable(true).show(ui.ctx(), |ui| {
                    if let Some((_, message, _)) = &self.core.scoped.pending_plate_loss_edit {
                        ui.label(message);
                    }
                    ui.label("旧版を除去して新領域を未設定にします。1 Undo で全 ID・割当・版・入力荷重を復元できます。確認待ちの間はモデル・履歴を更新しません。");
                    ui.horizontal(|ui| {
                        if ui.button("取り除いて編集").clicked() { choice = Some(true); }
                        if ui.button("キャンセル").clicked() { choice = Some(false); }
                    });
                });
            if let Some(window) = window {
                crate::theme::window_outline(&window.response);
            }
            if let Some(confirmed) = choice {
                self.resolve_plate_loss_edit(confirmed);
            }
        }

        if self.core.scoped.pending_unset_analysis.is_some() {
            let (floors, walls) = self.core.model.unset_plate_assignment_regions();
            let mut do_confirm = false;
            let mut do_cancel = false;
            let mut open = true;
            let window = egui::Window::new("未設定の割当領域の確認")
                .title_bar(true)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .open(&mut open)
                .show(ui.ctx(), |ui| {
                    ui.colored_label(
                        crate::theme::WARN_TEXT,
                        "未設定の床板・壁版割当領域が残っています。",
                    );
                    ui.label(
                        "未設定の領域は床荷重・躯体自重と壁の剛性が解析に入らず、\
                         応力・変形を過小評価し得ます。計算前に内容を確認してください。",
                    );
                    if !floors.is_empty() {
                        let list = floors
                            .iter()
                            .map(|id| format!("R{}", id.0))
                            .collect::<Vec<_>>()
                            .join(", ");
                        ui.label(format!("床板割当領域 {} 件: {}", floors.len(), list));
                    }
                    if !walls.is_empty() {
                        let list = walls
                            .iter()
                            .map(|id| format!("R{}", id.0))
                            .collect::<Vec<_>>()
                            .join(", ");
                        ui.label(format!("壁版割当領域 {} 件: {}", walls.len(), list));
                    }
                    ui.label("このまま計算を続行しますか？");
                    ui.horizontal(|ui| {
                        if ui.button("続行して計算").clicked() {
                            do_confirm = true;
                        }
                        if ui.button("キャンセル").clicked() {
                            do_cancel = true;
                        }
                    });
                });
            if let Some(window) = window {
                crate::theme::window_outline(&window.response);
            }
            if !open || do_cancel {
                self.cancel_pending_analysis();
            } else if do_confirm {
                self.resume_pending_analysis();
            }
        }

        let layout_input_focus = workspace::text_input_focus(ui);
        let toolbar = egui::Panel::top("top_toolbar")
            .frame(crate::theme::toolbar_frame())
            .show_inside(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    self.file_menu(ui);
                    if ui
                        .button("検索…")
                        .on_hover_text("対象・操作を検索（Ctrl+Shift+P）")
                        .clicked()
                    {
                        self.open_search(ui);
                    }
                    ui.separator();
                    let tabs = [
                        ("モデル", Tab::Model),
                        ("荷重", Tab::Loads),
                        ("解析", Tab::Analysis),
                        ("結果", Tab::Results),
                        ("設計", Tab::Design),
                        ("レポート", Tab::Report),
                    ];
                    for (label, tab) in &tabs {
                        let selected = self.ui.view.active_tab == *tab;
                        let stale_marker = match *tab {
                            Tab::Results | Tab::Design
                                if self.core.scoped.staleness.results_stale =>
                            {
                                "⚠"
                            }
                            _ => "",
                        };
                        let label_str = format!("{} {}", label, stale_marker);
                        if ui.selectable_label(selected, label_str).clicked() && !selected {
                            self.ui.view.active_tab = *tab;
                        }
                    }
                    ui.separator();
                    let can_undo = self.core.scoped.undo.can_undo();
                    let can_redo = self.core.scoped.undo.can_redo();
                    if ui
                        .add_enabled(can_undo, egui::Button::new("↶ Undo"))
                        .clicked()
                    {
                        self.undo_action();
                    }
                    if ui
                        .add_enabled(can_redo, egui::Button::new("↷ Redo"))
                        .clicked()
                    {
                        self.redo_action();
                    }
                });
            });

        workspace::retain_input_focus(ui, layout_input_focus, toolbar.response.rect);
        if self.ui.scoped.search.open {
            self.ui.scoped.search.previous_focus = layout_input_focus;
            self.search_ui(ui);
            return;
        }
        self.enter_workspace();

        egui::Panel::bottom("status_bar")
            .exact_size(ui.text_style_height(&egui::TextStyle::Body) + 8.0)
            .frame(crate::theme::status_bar_frame())
            .show_inside(ui, |ui| {
                crate::theme::apply_status_bar_visuals(ui);
                self.status_bar(ui);
            });

        let left_bar_width = panels::activity_bar_width();
        egui::Panel::left("left_activity_bar")
            .resizable(false)
            .exact_size(left_bar_width)
            .frame(panels::activity_bar_frame())
            .show_inside(ui, |ui| {
                self.left_activity_bar(ui);
            });

        let right_bar_width = panels::activity_bar_width();
        egui::Panel::right("right_activity_bar")
            .resizable(false)
            .exact_size(right_bar_width)
            .frame(panels::activity_bar_frame())
            .show_inside(ui, |ui| {
                self.right_activity_bar(ui);
            });

        if self.left_dock_visible() {
            let panel_size = egui::Panel::left(self.workspace_dock_id("left_dock"))
                .resizable(true)
                .default_size(self.ui.view.workspace.placement.widths[0])
                .size_range(180.0..=520.0)
                .frame(crate::theme::content_panel_frame())
                .show_inside(ui, |ui| {
                    crate::theme::panel_outline(ui, "dock Outline");
                    egui::ScrollArea::both()
                        .auto_shrink([false, false])
                        .show(ui, |ui| match self.ui.view.left_panel {
                            LeftPanel::Navigator => self.navigator_panel(ui),
                            LeftPanel::DrawTools => {
                                ui.label("作成設定は主領域の図の端に表示します。");
                                if ui.button("作成を閉じる").clicked() {
                                    self.ui.view.left_panel = LeftPanel::Navigator;
                                    self.reset_draw_modes();
                                }
                            }
                        });
                })
                .response
                .rect
                .width();
            self.ui.view.workspace.placement.widths[0] = panel_size;
        }

        if self.right_dock_visible() {
            let panel_size = egui::Panel::right(self.workspace_dock_id("right_dock"))
                .resizable(true)
                .default_size(self.ui.view.workspace.placement.widths[1])
                .size_range(220.0..=560.0)
                .frame(crate::theme::content_panel_frame())
                .show_inside(ui, |ui| {
                    crate::theme::panel_outline(ui, "dock Outline");
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| match self.ui.view.right_panel {
                            RightPanel::Inspector => self.inspector_panel(ui),
                            RightPanel::Preparation => {
                                ui.add_enabled_ui(self.study_is_main(), |ui| {
                                    self.preparation_panel(ui)
                                });
                            }
                            RightPanel::Static => self.static_panel(ui),
                            RightPanel::Eigen => {
                                ui.add_enabled_ui(self.study_is_main(), |ui| self.eigen_panel(ui));
                            }
                            RightPanel::Pushover => {
                                ui.add_enabled_ui(self.study_is_main(), |ui| {
                                    self.pushover_panel(ui)
                                });
                            }
                            RightPanel::TimeHistory => {
                                ui.add_enabled_ui(self.study_is_main(), |ui| {
                                    self.time_history_panel(ui)
                                });
                            }
                            RightPanel::LumpedMass => {
                                ui.add_enabled_ui(self.study_is_main(), |ui| {
                                    self.lumped_mass_analysis_panel(ui)
                                });
                            }
                        });
                })
                .response
                .rect
                .width();
            self.ui.view.workspace.placement.widths[1] = panel_size;
        }

        if self.ui.view.bottom_dock_open {
            let panel_size = egui::Panel::bottom(self.workspace_dock_id("bottom_dock"))
                .resizable(true)
                .default_size(self.ui.view.workspace.placement.widths[2])
                .size_range(80.0..=520.0)
                .frame(crate::theme::central_panel_frame())
                .show_inside(ui, |ui| {
                    ui.set_min_height(ui.available_height());
                    ui.horizontal(|ui| {
                        let log_label = format!("ログ ({})", self.core.log.entries.len());
                        if ui
                            .selectable_label(self.ui.view.bottom_tab == BottomTab::Log, log_label)
                            .clicked()
                        {
                            self.ui.view.bottom_tab = BottomTab::Log;
                        }
                        if ui
                            .selectable_label(self.ui.view.bottom_tab == BottomTab::Model, "モデル")
                            .clicked()
                        {
                            self.ui.view.bottom_tab = BottomTab::Model;
                        }
                        if ui
                            .selectable_label(self.ui.view.bottom_tab == BottomTab::Loads, "荷重")
                            .clicked()
                        {
                            self.ui.view.bottom_tab = BottomTab::Loads;
                        }
                        let prep_label = if self.core.scoped.staleness.preparation_stale {
                            "準備計算 *"
                        } else {
                            "準備計算"
                        };
                        if ui
                            .selectable_label(
                                self.ui.view.bottom_tab == BottomTab::Preparation,
                                prep_label,
                            )
                            .clicked()
                        {
                            self.ui.view.bottom_tab = BottomTab::Preparation;
                        }
                        let (diag_errors, diag_warnings) = self.diagnostics_counts();
                        let diag_label = if !self.core.scoped.staleness.diagnostics_stale
                            && (diag_errors > 0 || diag_warnings > 0)
                        {
                            format!("診断 (E{}/W{})", diag_errors, diag_warnings)
                        } else {
                            "診断".to_string()
                        };
                        if ui
                            .selectable_label(
                                self.ui.view.bottom_tab == BottomTab::Diagnostics,
                                diag_label,
                            )
                            .clicked()
                        {
                            self.ui.view.bottom_tab = BottomTab::Diagnostics;
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.button("✕").clicked() {
                                self.ui.view.bottom_dock_open = false;
                            }
                            if self.ui.view.bottom_tab == BottomTab::Log
                                && ui.button("クリア").clicked()
                            {
                                self.clear_log_action();
                            }
                            if self.ui.view.bottom_tab == BottomTab::Diagnostics
                                && ui.button("再チェック").clicked()
                            {
                                self.run_diagnostics();
                            }
                        });
                    });
                    ui.separator();
                    if self.ui.view.bottom_tab == BottomTab::Diagnostics
                        && self.core.scoped.staleness.diagnostics_stale
                    {
                        self.run_diagnostics();
                    }
                    match self.ui.view.bottom_tab {
                        BottomTab::Log => {
                            self.core.log.show(ui);
                        }
                        BottomTab::Model => {
                            if self.table_in_workspace(workspace::Content::Model) {
                                ui.label("モデル入力表は主領域に表示中です。");
                            } else {
                                if ui.button("モデル入力表を主領域に広げる").clicked()
                                {
                                    self.promote_table(workspace::Content::Model);
                                    if let Some(focus) = layout_input_focus {
                                        ui.ctx().memory_mut(|memory| memory.request_focus(focus));
                                    }
                                } else {
                                    self.workspace_table(ui, workspace::Content::Model);
                                }
                            }
                        }
                        BottomTab::Loads => {
                            if self.table_in_workspace(workspace::Content::Loads) {
                                ui.label("荷重入力表は主領域に表示中です。");
                            } else {
                                if ui.button("荷重入力表を主領域に広げる").clicked() {
                                    self.promote_table(workspace::Content::Loads);
                                    if let Some(focus) = layout_input_focus {
                                        ui.ctx().memory_mut(|memory| memory.request_focus(focus));
                                    }
                                } else {
                                    self.workspace_table(ui, workspace::Content::Loads);
                                }
                            }
                        }
                        BottomTab::Preparation => {
                            crate::prep_view::preparation_panel(ui, self);
                        }
                        BottomTab::Diagnostics => {
                            if self.core.scoped.diagnostics.is_empty() {
                                ui.colored_label(
                                    crate::theme::GOOD_GREEN,
                                    "問題は見つかりませんでした",
                                );
                            } else {
                                egui::ScrollArea::vertical()
                                    .id_salt("bottom_diag")
                                    .auto_shrink([false, false])
                                    .show(ui, |ui| {
                                        for i in 0..self.core.scoped.diagnostics.len() {
                                            let (color, icon, message, target) = {
                                                let d = &self.core.scoped.diagnostics[i];
                                                let color = match d.severity {
                                                    DiagSeverity::Error => crate::theme::ERROR_RED,
                                                    DiagSeverity::Warning => {
                                                        crate::theme::WARN_TEXT
                                                    }
                                                    DiagSeverity::Info => crate::theme::UI_TEXT,
                                                };
                                                let icon = match d.severity {
                                                    DiagSeverity::Error | DiagSeverity::Warning => {
                                                        "⚠"
                                                    }
                                                    DiagSeverity::Info => "ℹ",
                                                };
                                                (color, icon, d.message.clone(), d.target)
                                            };
                                            let text = egui::RichText::new(format!(
                                                "{} {}",
                                                icon, message
                                            ))
                                            .color(color);
                                            if let Some(target) = target {
                                                let resp = ui
                                                    .selectable_label(false, text)
                                                    .on_hover_text("クリックで 3D 選択");
                                                if resp.clicked() {
                                                    self.select_diagnostic_target(target);
                                                }
                                            } else {
                                                ui.label(text);
                                            }
                                        }
                                    });
                            }
                        }
                    }
                })
                .response
                .rect
                .height();
            self.ui.view.workspace.placement.widths[2] = panel_size;
        }

        egui::CentralPanel::default()
            .frame(crate::theme::central_panel_frame())
            .show_inside(ui, |ui| self.workspace_panel(ui));
        self.persist_workspace();

        self.load_editor_ui(ui.ctx());
    }
}

/// 要素の構造種別が鋼系（S・CFT）か。
///
/// 判定は断面と材料から `sepika_core::structure_kind` が行う。断面形状は
/// 見た目であって力学的な性質ではないため、材料の区分を主体に判定する。
fn elem_is_steel(
    elem: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
) -> bool {
    sepika_core::structure_kind::member_structure_kind(model, elem).is_steel_like()
}

/// ナビゲータの部材グループ（鋼材部材, RC部材）へ振り分けた要素 ID。
///
/// 対象は材料を持つ要素（[`sepika_core::model::ElementKind::requires_section_and_material`]）
/// に限る。仕口パネル・節点バネ・制振ダンパーは材料を持たないのが正常で、
/// 材種で分けようがない。特に仕口パネルは準備計算が接合部ごとに自動生成するため、
/// 除外しないと「鋼系でないもの」＝RC 部材へ生成数だけ流れ込み、純 S 造の建物でも
/// RC 部材が多数あるように見えてしまう。
#[cfg(feature = "gui")]
fn member_material_groups(model: &sepika_core::model::Model) -> (Vec<ElemId>, Vec<ElemId>) {
    let mut steel = Vec::new();
    let mut rc = Vec::new();
    for e in model
        .elements
        .iter()
        .filter(|e| e.kind.requires_section_and_material())
    {
        if elem_is_steel(e, model) {
            steel.push(e.id);
        } else {
            rc.push(e.id);
        }
    }
    (steel, rc)
}
#[cfg(test)]
mod tests;
#[cfg(test)]
mod wall_material_tests;

#[cfg(all(test, feature = "gui"))]
mod focus_id_remap_tests;

#[cfg(all(test, feature = "gui"))]
mod coordinate_edit_tests;

#[cfg(test)]
mod assignment_identity_tests;

#[cfg(all(test, feature = "gui"))]
mod cft_material_tests;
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
mod secondary_cft_tests;

#[cfg(test)]
mod reference_identity_acceptance_tests;

#[cfg(all(test, feature = "gui"))]
mod frame_node_count_tests;

#[cfg(all(test, feature = "gui"))]
mod lip_channel_geometry_tests;

#[cfg(all(test, feature = "gui"))]
mod rc_wall_direction_tests;

#[cfg(test)]
mod rc_wall_cracking_tests;
#[cfg(test)]
pub(crate) mod rc_wall_side_column_tests;
#[cfg(all(test, feature = "gui"))]
mod src_panel_tests;

#[cfg(test)]
mod time_history_restart_tests;
#[cfg(test)]
mod vibration_ownership_tests;

#[cfg(all(test, feature = "gui"))]
mod nonnodal_quantity_acceptance_tests;

#[cfg(test)]
pub(crate) mod src_ql_acceptance_tests;

#[cfg(all(test, feature = "gui"))]
mod beam_placement_tests;

#[cfg(all(test, feature = "gui"))]
mod girder_weight_tests;

#[cfg(all(test, feature = "gui"))]
mod stale_auto_load_save_tests;

#[cfg(all(test, feature = "gui"))]
mod slab_placement_tests;

#[cfg(feature = "gui")]
impl std::ops::Deref for UiViewState {
    type Target = crate::viewer::ViewportState;
    fn deref(&self) -> &Self::Target {
        &self.viewport
    }
}
#[cfg(feature = "gui")]
impl std::ops::DerefMut for UiViewState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.viewport
    }
}

#[cfg(test)]
mod beam_bolt_tests;
#[cfg(test)]
mod post_design_tests;

#[cfg(test)]
pub(crate) mod cft_column_buckling_tests;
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
