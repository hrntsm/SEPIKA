use sepika_core::ids::{
    ElemId, LoadCaseId, LumpedVibrationCaseId, MaterialId, NodeId, SectionId, VibrationCaseId,
};
#[cfg(test)]
use sepika_design_jp::LoadTerm;
use sepika_solver::statics::analysis::{AiMode, SeismicDir};

use sepika_app::app::App as Session;
pub use sepika_app::app::*;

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
    /// 壁版（断面・開口・柱際スリット・割当領域）
    WallPlates,
    /// S造検定属性（横座屈長さ・座屈長さの直接入力）
    SteelAttrs,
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

/// 設計タブ内の切替（検定表・終局検定表・MN相関曲面ビュー）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DesignView {
    #[default]
    Table,
    /// 終局検定（終局せん断・付着余裕度）。
    Ultimate,
    MnSurface,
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
/// 3D ビューでクリックした割当領域（床板・壁版の割当ダイアログの対象）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegionAssignTarget {
    Floor(sepika_core::ids::FloorPlateAssignmentRegionId),
    Wall(sepika_core::ids::WallPlateAssignmentRegionId),
}

/// 3D で二次部材の配置作業範囲として選んだ親領域。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorkScope {
    /// 床領域（小梁の作業範囲）。
    Floor(sepika_core::ids::FloorRegionId),
    /// 壁領域（間柱の作業範囲）。
    Wall(sepika_core::ids::WallRegionId),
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

fn log_color(level: LogLevel) -> egui::Color32 {
    match level {
        LogLevel::Error => crate::theme::ERROR_RED,
        LogLevel::Notice => crate::theme::WARN_TEXT,
        LogLevel::Info => crate::theme::UI_TEXT,
    }
}
fn show_log(log: &EventLog, ui: &mut egui::Ui) {
    if log.entries.is_empty() {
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
            for (i, entry) in log.entries.iter().enumerate() {
                let bg = if i % 2 == 1 {
                    crate::theme::lighten(crate::theme::UI_BACKGROUND, 0.6)
                } else {
                    crate::theme::WHITE
                };
                let color = log_color(entry.level);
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
                                    egui::RichText::new(format!("[{}]", entry.timestamp_label()))
                                        .color(color),
                                );
                            });
                            ui.add(
                                egui::Label::new(egui::RichText::new(&entry.message).color(color))
                                    .wrap(),
                            );
                        });
                    });
            }
        });
}

#[derive(Default)]
pub struct App {
    pub session: Session,
    pub ui: UiState,
}
impl std::ops::Deref for App {
    type Target = Session;
    fn deref(&self) -> &Session {
        &self.session
    }
}
/// 画面の状態。
///
/// 画面の配置はモデルをまたいで引き継ぎ、選択と入力途中の値は案ごとに保持する。
#[derive(Default)]
pub struct UiState {
    /// 現在のモデルに紐づく画面状態。モデルを差し替えると丸ごと破棄される。
    pub scoped: UiModelScoped,
    /// モデルをまたいで持ち越す画面状態。
    pub view: UiViewState,
    pub(crate) study: study::StudyView,
}

/// 現在のモデルに紐づく画面状態（モデル従属状態）。
///
/// モデルの ID・添字・キャッシュを握るもの（選択・ナビゲータの注目対象・入力途中の
/// ドラフト・詳細ウィンドウの選択部材とそのキャッシュ・作成モードの選択節点）を
/// ここへ置く。[`App::load_model`] が `Default::default()` の代入で丸ごと破棄する。
pub struct UiModelScoped {
    pub(crate) modeling_analysis: crate::viewer::ModelingAnalysis,
    pub(crate) search: search::Search,
    pub opened_reference: Option<references::TargetReference>,
    pub reference_snapshot: Option<(String, references::RecordedCalculationInput)>,
    pub(crate) reference_snapshot_return: Option<workspace::EvidenceReturn>,
    pub(crate) result_evidence: Option<result_evidence::ResultEvidence>,
    pub selection: GeometrySelection,
    /// 節点座標の編集バッファ（model.nodes に同期）
    pub node_edit: Vec<[String; 3]>,
    /// 節点テーブルのグリッド操作ウィジェット状態（選択・編集モード・フラッシュ等）
    pub node_grid: crate::grid::GridWidget,
    pub boundary_node: Option<NodeId>,
    /// 節点追加フォームの入力中座標（境界条件の編集とは別の独立 UI）
    pub node_draft: [String; 3],
    /// 節点追加時に既存節点と同一座標だった場合の追加保留座標。
    /// セットされている間は確認ダイアログを表示し、ユーザの判断を待つ。
    pub pending_duplicate_node_coord: Option<[f64; 3]>,
    /// ナビゲータ（左ペイン）状態
    pub nav: Navigator,
    /// 材料IDの挿入・削除を反映したUndo revision。セルドラフトを別材料へ引き継がない。
    pub material_id_revision: u64,
    /// 荷重ケース名称の編集中入力。モデル切替時に破棄する。
    pub(crate) load_case_name_draft: Option<crate::tables::loads::LoadCaseNameDraft>,
    /// モデル切替後、材料表の一時入力だけを初回描画で破棄する。
    pub reset_material_inputs: bool,
    /// MN 相関曲面ビューの状態（断面選択・材料強度・表示切替・カメラ等）
    pub mn_view: crate::mn_view::MnViewState,
    /// ヒンジ図でクリック選択された部材（ヒンジ詳細ウィンドウの表示対象。
    /// `None` はウィンドウ非表示）。
    pub hinge_detail_elem: Option<sepika_core::ids::ElemId>,
    /// ヒンジ詳細ウィンドウの表示ビューキャッシュ（断面のファイバー分割・曲面構築は
    /// 数十msかかりうるため、選択部材・表示ステップ・モデル編集のフィンガープリントが
    /// 一致する限り `HingeView` を再生成しない）。
    pub hinge_view_cache: Option<crate::viewer::hinge::HingeViewCache>,
    pub hinge_detail_source: Option<(usize, SeismicDir)>,
    /// 時刻歴モードでクリック選択された部材（履歴・検定ウィンドウの表示対象。
    /// `None` はウィンドウ非表示）。
    pub th_detail_elem: Option<sepika_core::ids::ElemId>,
    /// 時刻歴詳細ウィンドウの零長の節点ばねN-δ ループで選択中の成分
    /// （中-2）。`(部材, 成分)` を保持し、`th_detail_elem` と部材が一致しない場合は
    /// 既定の軸方向へ戻す。`None` は未選択。
    pub th_detail_axial_component: Option<(
        sepika_core::ids::ElemId,
        crate::viewer::th_detail::AxialComponent,
    )>,
    /// 断面作成UI のドラフト（UI-3）
    pub section_draft: crate::section_editor::SectionEditorDraft,
    /// 断面カタログ選択UI のドラフト（Shape→Family→Name）
    pub catalog_draft: crate::section_editor::CatalogDraft,
    /// 断面タブ「制振要素」パネルのドラフト状態（`AddDamperDef`/`UpdateDamperDef` 用）
    pub damper_def_draft: crate::damper_def_editor::DamperDefDraft,
    /// ビューアの梁作成モード（ON 中はクリックで節点を選び 2 点で梁を作る）
    pub beam_draw_mode: bool,
    pub draw_section_assignment: Option<panels::draw_tools::PendingSectionAssignment>,
    /// 梁作成モードで選択済みの始点節点（2 点目で梁を生成しリセット）
    pub beam_draw_first: Option<crate::viewer::space_grid::SnapPoint>,
    /// ビューアの壁作成モード（ON 中はクリックで壁版割当領域を選ぶ）
    pub wall_draw_mode: bool,
    /// ビューアのスラブ作成モード（ON 中はクリックで床板割当領域を選ぶ）。
    pub slab_draw_mode: bool,
    /// 3D ビューでクリックした割当領域（床板・壁版の割当ダイアログの対象）。
    /// ダイアログを閉じると `None`。
    pub region_assign_dialog: Option<RegionAssignTarget>,
    /// 荷重の追加・編集モーダルの状態（開いていなければ `None`）。
    /// ナビゲータの荷重ツリーから開く。対象を 3D で選ぶ間はモーダルを閉じるため、
    /// 入力内容はここに保持され続ける（`crate::load_editor`）。
    pub load_editor: Option<crate::load_editor::LoadEditor>,
    /// 解析パネル「静的解析」で選択中の単体実行の対象（荷重ケース／荷重組合せ）。
    /// `None` は未選択（荷重ケースの先頭を既定として扱う）。
    pub analysis_target: Option<StaticTarget>,
    /// 荷重タブ「荷重組合せ」自動生成 UI のドラフト状態
    pub combo_draft: ComboDraft,
    /// モデルタブ「スラブ」追加フォームのドラフト状態
    pub slab_draft: crate::tables::slabs::SlabDraft,
    /// 床タブ・壁版タブ「二次部材」配置フォームのドラフト状態
    pub secondary_draft: crate::tables::secondary::SecondaryMemberDraft,
    /// 3D で選択した作業範囲（親の床領域・壁領域）。`None` は未選択。
    pub work_scope: Option<WorkScope>,
    /// ビューアの小梁配置モード（ON 中は床領域を選び、支持部材を 2 点クリック）
    pub beam_place_mode: bool,
    /// ビューアの間柱配置モード（ON 中は壁領域を選び、支持部材を 2 点クリック）
    pub post_place_mode: bool,
    /// 配置モードで 1 点目に選んだ支持部材アンカー（2 点目で配置してリセット）
    pub member_place_first: Option<sepika_core::model::SecondaryMemberAnchor>,
    /// 階の追加フォームの入力 `(階名, 階レベル [mm])`。
    pub new_story_draft: (String, f64, f64),
    /// 階への複製ダイアログ（`① 準備計算 > 階の定義 > ⧉`）の入力状態。
    /// 差し替え前のモデルの階を指したままにすると別の階へ配ってしまうため、
    /// モデル差し替えでは選択ごと閉じる。
    pub story_copy: crate::story_copy_view::StoryCopyState,
    /// 解析タブ「階の定義」表で確定した編集コマンドの適用待ちキュー。
    ///
    /// 階の削除・標高変更（`DeleteStory` / `SetStoryLevel`）は `StoryId` の
    /// 繰り上げ・並べ替えを伴うため、モデルへの反映は 1 フレーム 1 コマンドに
    /// 限定する。同一フレームで複数セルの編集が確定した場合も、このキューへ
    /// 残し、以降のフレームで 1 コマンドずつ確実に適用する（破棄しない）。
    /// 新規作成・読込時は `reset_gui_state` で空にする（永続化しない）。
    pub pending_story_cmds: std::collections::VecDeque<Box<dyn sepika_edit::EditCommand>>,
    /// モデルタブ「壁版」フォームのドラフト状態
    pub wall_plate_draft: crate::tables::wall_plates::WallPlateDraft,
    /// モデルタブ「通り芯」の通り名編集のドラフト状態
    pub axis_name_draft: crate::tables::axes::AxisNameDraft,
    /// 荷重タブ「荷重計算条件」フォームのドラフト状態
    pub load_cfg_draft: crate::tables::load_cfg::LoadCfgDraft,
    /// モデルタブ「S造検定属性」フォームのドラフト状態
    pub steel_attr_draft: crate::tables::steel_attrs::SteelAttrDraft,
}

impl Default for UiModelScoped {
    fn default() -> Self {
        Self {
            modeling_analysis: Default::default(),
            search: Default::default(),
            opened_reference: None,
            reference_snapshot: None,
            reference_snapshot_return: None,
            result_evidence: None,
            selection: GeometrySelection::default(),
            node_edit: Vec::new(),
            node_grid: crate::grid::GridWidget::new(),
            boundary_node: None,
            node_draft: ["0".to_string(), "0".to_string(), "0".to_string()],
            pending_duplicate_node_coord: None,
            nav: Navigator::default(),
            material_id_revision: 0,
            load_case_name_draft: None,
            reset_material_inputs: true,
            mn_view: crate::mn_view::MnViewState::default(),
            hinge_detail_elem: None,
            hinge_view_cache: None,
            hinge_detail_source: None,
            th_detail_elem: None,
            th_detail_axial_component: None,
            section_draft: crate::section_editor::SectionEditorDraft::default(),
            catalog_draft: crate::section_editor::CatalogDraft::default(),
            damper_def_draft: crate::damper_def_editor::DamperDefDraft::default(),
            beam_draw_mode: false,
            draw_section_assignment: None,
            beam_draw_first: None,
            wall_draw_mode: false,
            slab_draw_mode: false,
            region_assign_dialog: None,
            load_editor: None,
            analysis_target: None,
            combo_draft: ComboDraft::default(),
            slab_draft: crate::tables::slabs::SlabDraft::default(),
            secondary_draft: crate::tables::secondary::SecondaryMemberDraft::default(),
            work_scope: None,
            beam_place_mode: false,
            post_place_mode: false,
            member_place_first: None,
            new_story_draft: (String::new(), 0.0, 0.0),
            story_copy: crate::story_copy_view::StoryCopyState::default(),
            pending_story_cmds: std::collections::VecDeque::new(),
            wall_plate_draft: crate::tables::wall_plates::WallPlateDraft::default(),
            axis_name_draft: crate::tables::axes::AxisNameDraft::default(),
            load_cfg_draft: crate::tables::load_cfg::LoadCfgDraft::default(),
            steel_attr_draft: crate::tables::steel_attrs::SteelAttrDraft::default(),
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
    pub workspace: workspace::Workspace,
    pub viewport: crate::viewer::ViewportState,
    pub active_tab: Tab,
    /// モデルタブ内のサブタブ
    pub model_tab: ModelTab,
    /// 左ドック（ナビゲータ／編集パネル）の表示状態
    pub left_dock_open: bool,
    /// 左ドックの表示パネル（ナビゲータ／作成パレット）
    pub left_panel: LeftPanel,
    /// 右ドック（インスペクタ／準備計算／解析）の表示状態
    pub right_dock_open: bool,
    /// 右ドックの表示パネル（インスペクタ／準備計算／解析）
    pub right_panel: RightPanel,
    /// 下ドック（ログ／編集テーブル）の表示状態。既定で開き、イベントログを
    /// 起動直後から見えるようにする（処理の経過が常時追える Zed のターミナル相当）。
    pub bottom_dock_open: bool,
    /// 下ドックの表示タブ（ログ／モデル編集／荷重編集）
    pub bottom_tab: BottomTab,
    /// 結果タブ内の表示切替（3D / 時刻歴）
    pub results_view: ResultsView,
    /// 設計タブ内の表示切替（検定表 / MN相関曲面）
    pub design_view: DesignView,
    /// ヒンジ詳細ウィンドウの N-M 相関図（3D ワイヤーフレーム）用カメラ状態
    /// （`viewer::CameraState` を再利用し、断面詳細ビューと同じ操作感にする）。
    pub hinge_mn_camera: crate::viewer::CameraState,
    /// 時刻歴詳細ウィンドウの梁・柱ループで表示する曲げ軸（true=強軸Mz／false=弱軸My）。
    pub th_detail_axis_z: bool,
    /// 時刻歴グラフの表示項目選択
    pub time_history_source: sepika_solver::dynamic::timehistory::HistoryChannel,
    /// 時刻歴結果タブの表示モード（時刻歴波形／層応答分布）
    pub time_history_view_mode: crate::time_history_view::TimeHistoryViewMode,
    /// 層応答分布グラフの表示項目選択
    pub story_response_kind: crate::story_response::StoryResponseKind,
    /// 層応答分布グラフの方向選択（記録済みの X・Y いずれか）
    pub story_response_dir: crate::story_response::StoryRespDir,
    /// 「🌊 波形を保存…」で選んだファイルが波形ライブラリに同名で既に存在し、
    /// 上書き確認ダイアログの表示待ちであることを示す（パスは登録元）。
    pub pending_wave_register: Option<std::path::PathBuf>,
    /// 架構作成ウィザード（`ファイル > 新規（架構ウィザード）…`）の入力状態。
    pub frame_wizard: crate::frame_wizard::FrameWizardState,
    /// 下ドック「準備計算」タブの状態（表示切替）
    pub prep_view: crate::prep_view::PrepViewState,
}

impl Default for UiViewState {
    fn default() -> Self {
        Self {
            viewport: crate::viewer::ViewportState::default(),
            workspace: workspace::Workspace::default(),
            active_tab: Tab::Model,
            model_tab: ModelTab::default(),
            left_dock_open: true,
            left_panel: LeftPanel::default(),
            right_dock_open: true,
            right_panel: RightPanel::default(),
            bottom_dock_open: true,
            bottom_tab: BottomTab::default(),
            results_view: ResultsView::default(),
            design_view: DesignView::default(),
            hinge_mn_camera: crate::viewer::CameraState::default(),
            th_detail_axis_z: true,
            time_history_source: sepika_solver::dynamic::timehistory::HistoryChannel::NodeDisp,
            time_history_view_mode: crate::time_history_view::TimeHistoryViewMode::default(),
            story_response_kind: crate::story_response::StoryResponseKind::default(),
            story_response_dir: crate::story_response::StoryRespDir::default(),
            pending_wave_register: None,
            frame_wizard: crate::frame_wizard::FrameWizardState::default(),
            prep_view: crate::prep_view::PrepViewState::default(),
        }
    }
}

/// 荷重組合せ自動生成 UI のドラフト（GUI 専用）。DL/LL は必須、地震X/Y・積雪は任意。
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

mod actions;
mod nav_loads;
mod nav_model;
mod nav_results;
mod nav_vibration;
pub mod node_grid;
#[cfg(test)]
mod node_grid_tests;
pub(crate) mod panels;
pub mod references;
pub mod result_evidence;
mod search;
pub mod study;
mod workspace;

/// 保存（Windows/Linux: Ctrl+S、macOS: ⌘S）。
pub(crate) const SHORTCUT_SAVE: egui::KeyboardShortcut =
    egui::KeyboardShortcut::new(egui::Modifiers::COMMAND, egui::Key::S);

/// 名前を付けて保存（Windows/Linux: Ctrl+Shift+S、macOS: ⇧⌘S）。
pub(crate) const SHORTCUT_SAVE_AS: egui::KeyboardShortcut = egui::KeyboardShortcut::new(
    egui::Modifiers::COMMAND.plus(egui::Modifiers::SHIFT),
    egui::Key::S,
);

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

impl eframe::App for App {
    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        crate::theme::UI_BACKGROUND.to_normalized_gamma_f32()
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.app_ui(ui);
    }
}

impl App {
    fn app_ui(&mut self, ui: &mut egui::Ui) {
        if self.session.studies.running.is_some() {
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
            if self.session.core.scoped.job.is_some() {
                self.poll_job();
                ui.ctx()
                    .request_repaint_after(std::time::Duration::from_millis(100));
            }
            self.search_ui(ui);
            return;
        }
        self.ui.view.workspace.compact = ui.max_rect().width() < 1100.0;
        self.apply_pending_story_command();
        if self.session.core.scoped.job.is_some() {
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

        if self.session.core.scoped.pending_save_recording.is_some() {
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
                    if let Some((_, size_mb)) = &self.session.core.scoped.pending_save_recording {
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

        if self.session.core.scoped.pending_plate_loss_edit.is_some() {
            let mut choice = None;
            let window = egui::Window::new("境界変更で旧版を取り除きます")
                .collapsible(false).resizable(true).show(ui.ctx(), |ui| {
                    if let Some((_, message, _)) = &self.session.core.scoped.pending_plate_loss_edit {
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

        if self.session.core.scoped.pending_unset_analysis.is_some() {
            let (floors, walls) = self.session.core.model.unset_plate_assignment_regions();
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
                self.session.cancel_pending_analysis();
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
                                if self.session.core.scoped.staleness.results_stale =>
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
                    let can_undo = self.session.core.scoped.undo.can_undo();
                    let can_redo = self.session.core.scoped.undo.can_redo();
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
                        let log_label = format!("ログ ({})", self.session.core.log.entries.len());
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
                        let prep_label = if self.session.core.scoped.staleness.preparation_stale {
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
                        let diag_label = if !self.session.core.scoped.staleness.diagnostics_stale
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
                                self.session.run_diagnostics();
                            }
                        });
                    });
                    ui.separator();
                    if self.ui.view.bottom_tab == BottomTab::Diagnostics
                        && self.session.core.scoped.staleness.diagnostics_stale
                    {
                        self.session.run_diagnostics();
                    }
                    match self.ui.view.bottom_tab {
                        BottomTab::Log => {
                            show_log(&self.session.core.log, ui);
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
                            ui.collapsing("入力の修正先", |ui| {
                                ui.label("下部の「モデル」で、節点は「節点」、支点は「境界条件」、断面の割当は「部材」または「スラブ」で変更します。");
                                ui.label("「断面」で断面形状・材料の割当・配筋を、「材料」で材料区分・Fc・Fy を変更します。");
                                ui.label("荷重ケースは下部の「荷重」で作成します。階の生成と地震力の再計算は、右側の「① 準備計算」で「準備計算 実行」を選びます。");
                            });
                            if self.session.core.scoped.diagnostics.is_empty() {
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
                                                let d = &self.session.core.scoped.diagnostics[i];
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

/// 要素の構造種別が鋼系（S）か。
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
mod beam_placement_tests;
#[cfg(test)]
mod coordinate_edit_tests;
#[cfg(test)]
mod focus_id_remap_tests;
#[cfg(test)]
mod frame_node_count_tests;
#[cfg(test)]
mod girder_weight_tests;
#[cfg(test)]
mod rc_wall_direction_tests;
#[cfg(test)]
mod slab_placement_tests;
#[cfg(test)]
mod stale_auto_load_save_tests;
impl std::ops::Deref for UiViewState {
    type Target = crate::viewer::ViewportState;
    fn deref(&self) -> &Self::Target {
        &self.viewport
    }
}
impl std::ops::DerefMut for UiViewState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.viewport
    }
}

pub(crate) mod confirmations;

#[cfg(test)]
pub(crate) mod assignment_identity_tests;

#[cfg(test)]
pub(crate) mod beam_bolt_tests;

#[cfg(test)]
pub(crate) mod design_input_tests;

#[cfg(test)]
pub(crate) mod post_design_tests;

#[cfg(test)]
pub(crate) mod rc_column_ductility_tests;

#[cfg(test)]
pub(crate) mod rc_wall_cracking_tests;

#[cfg(test)]
pub(crate) mod rc_wall_side_column_tests;

#[cfg(test)]
pub(crate) mod reference_identity_acceptance_tests;

#[cfg(test)]
pub(crate) mod result_contract_tests;

#[cfg(test)]
pub(crate) mod shear_area_acceptance_tests;

#[cfg(test)]
pub(crate) mod steel_column_k_tests;

#[cfg(test)]
pub(crate) mod steel_column_span_tests;

#[cfg(test)]
pub(crate) mod tests;

#[cfg(test)]
pub(crate) mod time_history_tests;

#[cfg(test)]
pub(crate) mod vibration_ownership_tests;

#[cfg(test)]
pub(crate) mod wall_material_tests;

#[cfg(test)]
pub(crate) mod inspector_tests;

#[cfg(test)]
pub(crate) mod preparation_tests;

#[cfg(test)]
pub(crate) mod validity_tests;

#[cfg(test)]
pub(crate) mod purpose_tests;

#[cfg(test)]
pub(crate) mod lumped_mass_tests;

#[cfg(test)]
pub(crate) mod linear_tests;

#[cfg(test)]
pub(crate) mod holding_adoption_tests;

#[cfg(test)]
pub(crate) mod study_input_tests;

#[cfg(test)]
pub(crate) mod steel_route_tests;

#[cfg(test)]
pub(crate) mod ultimate_rc_tests;

#[cfg(test)]
pub(crate) mod bond_tests;

#[cfg(test)]
pub(crate) mod beam_tests;

#[cfg(test)]
pub(crate) mod rc_column_boundary_tests;

#[cfg(test)]
#[path = "../../../sepika-app/tests/support/ovika_test_helpers.rs"]
mod ovika_test_helpers;

#[cfg(test)]
impl App {
    fn session_mut(&mut self) -> &mut Session {
        &mut self.session
    }
}
