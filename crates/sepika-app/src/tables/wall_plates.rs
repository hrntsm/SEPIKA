//! 壁版（`Model.wall_plates` = [`WallPlate`]: 断面・開口・耐震スリット・取付き先）
//! の編集 UI。
//!
//! 壁の入力の正は壁版であり、解析用の壁要素（`ElementKind::Wall`）はモデルに
//! 保存せず準備計算・解析の直前に生成する（D5）。したがってこのタブは
//! `Model.elements` ではなく `Model.wall_plates` を対象にする。
//!
//! 編集は `sepika_edit::{SetWallPlateSection, SetWallPlateAttrs,
//! SetAttachedWallPlateAnchor, SetAttachedWallPlateExtent, AddAttachedWallPlate,
//! AssignWallPlateToRegion, SetWallPlateRegionNoPlate, UnsetWallPlateRegion,
//! DeleteWallPlate}` 経由（undo 対応）。
//! 併せて、建物一律の複数開口の取り扱い（`Model.multi_opening_mode`）を
//! `sepika_edit::SetMultiOpeningMode` 経由で編集する（undo 対応）。
//!
//! # 断面は即時反映、開口はフォーム＋適用
//!
//! 断面の割当は選択肢からの単純な差し替えなので、床板（[`crate::tables::slabs`]）
//! と同じく一覧のセルで即時反映する。開口（`opening_area` と `openings` は
//! 相互依存があり、入力途中に不正な文字列を経由する）だけはフォームへ集め、
//! 「適用」で 1 つの `SetWallPlateAttrs` として発行する。

use crate::app::App;
use sepika_core::ids::{MaterialId, NodeId, SectionId, WallPlateAssignmentRegionId, WallPlateId};
use sepika_core::model::{
    AreaLoad, LoadTransfer, MaterialCategory, MultiOpeningMode, PlateAssignment, RegionAnchor,
    SrcWallSteelPlate, WallOpening, WallPlate, WallPlateShape,
};
use sepika_core::units::{to_display, to_internal};
use sepika_edit::{
    AddAttachedWallPlate, AssignWallPlateToRegion, DeleteWallPlate, SetAttachedWallPlateAnchor,
    SetAttachedWallPlateExtent, SetMultiOpeningMode, SetWallPlateAttrs, SetWallPlateRegionNoPlate,
    SetWallPlateSection, UnsetWallPlateRegion,
};

/// 複数開口の取り扱い（`MultiOpeningMode`）の選択肢一覧（UI 表示順）。
const MULTI_OPENING_MODES: [MultiOpeningMode; 3] = [
    MultiOpeningMode::Equivalent,
    MultiOpeningMode::Envelope,
    MultiOpeningMode::Auto,
];

/// `MultiOpeningMode` の表示ラベル（RC規準「耐震壁の開口」の用語）。
fn multi_opening_mode_label(mode: MultiOpeningMode) -> &'static str {
    match mode {
        MultiOpeningMode::Equivalent => "等価開口とする",
        MultiOpeningMode::Envelope => "包絡する",
        MultiOpeningMode::Auto => "包絡開口・等価開口自動判定",
    }
}

/// 壁版フォームのドラフト状態（GUI 専用）。
///
/// 上段は既存の壁版を編集するフォーム（`target` を選ぶと `synced_for` の壁版の
/// 現在値でバッファを初期化し、「適用」で `SetWallPlateAttrs` を発行する）。
/// 下段の `add_*` は「取り付く壁版を追加」フォームの入力欄。
#[derive(Clone, Debug, Default)]
pub struct WallPlateDraft {
    pub src_saved: Option<(bool, Option<SrcWallSteelPlate>)>,
    pub src_wall_detailing_confirmed: bool,
    pub src_steel_enabled: bool,
    pub src_steel_material: Option<MaterialId>,
    pub src_steel_thickness_mm: String,
    pub src_steel_transfer_confirmed: bool,
    pub dl_support: Option<sepika_core::model::WallDlSupport>,
    pub self_weight_shares: Vec<f64>,
    /// 編集対象の壁版。
    pub target: Option<WallPlateId>,
    /// バッファを初期化した対象（`target` と異なれば model 値で再同期する）。
    pub synced_for: Option<WallPlateId>,
    /// 開口面積 `[mm²]` の入力バッファ（`openings` が空の場合のみ有効）。
    pub opening_area: String,
    /// 開口部重量 `[N]` の入力バッファ。
    pub opening_weight: String,
    /// 耐震スリット（4 辺）。柱際の添字は `WallPlate::column_face_nodes` の並び。
    pub slit: sepika_core::model::WallSlit,
    /// 個別開口寸法の入力バッファ。1行1開口または「,」区切りで
    /// `幅x高さ` または `幅x高さ@x,z`（位置指定付き）を入力する。
    /// 空文字列は「個別開口なし（`opening_area` を使用）」を表す。
    pub openings: String,
    /// 仕上げ・増打ちの面荷重を入力順に保持する。
    pub loads: Vec<WallAreaLoadDraft>,

    /// 追加フォーム: 取付き先を床領域（自立壁）にするか。false は線（大梁・柱頭）。
    pub add_to_floor_region: bool,
    /// 追加フォーム: 取付き線の両端、または自立壁の始点・終点。
    pub add_nodes: [Option<NodeId>; 2],
    /// 追加フォーム: 立ち上がり高さ `[mm]`（始端側・終端側。負なら垂れ壁）。
    pub add_extent: [String; 2],
    /// 追加フォーム: 高さを階高いっぱいにするか（自立壁のみ）。
    pub add_story_height: bool,
    /// 追加フォーム: 取付き線に載る壁版の荷重の出口。
    pub add_transfer: LoadTransfer,
    /// 追加フォーム: 取付き線上の無次元区間 `[t_i, t_j]`。床領域アンカーでは使わない。
    pub add_span: [f64; 2],
    /// 追加フォーム: 断面（板厚・材料）。
    pub add_section: Option<SectionId>,

    /// 囲まれた壁版追加フォーム: 境界 4 節点（反時計回り）。
    pub add_enclosed_nodes: [Option<NodeId>; 4],
    /// 囲まれた壁版追加フォーム: 断面。
    pub add_enclosed_section: Option<SectionId>,
}

/// 付加荷重1行分の名称と強度 [kN/m²]。
#[derive(Clone, Debug)]
pub struct WallAreaLoadDraft {
    pub kind: String,
    pub value: String,
    original: AreaLoad,
}

impl WallAreaLoadDraft {
    fn new(load: AreaLoad) -> Self {
        Self {
            kind: load.kind.clone(),
            value: to_display::area_load_kn_per_m2(load.value).to_string(),
            original: load,
        }
    }

    fn parsed(&self) -> Option<AreaLoad> {
        let display = parse_area_load_kn_per_m2(&self.value)?;
        // 単位変換を往復すると未編集の強度も丸め誤差で変わり得る。
        let value =
            if self.value == to_display::area_load_kn_per_m2(self.original.value).to_string() {
                self.original.value
            } else {
                to_internal::area_load_kn_per_m2(display)
            };
        value.is_finite().then(|| AreaLoad {
            kind: self.kind.clone(),
            value,
        })
    }
}

/// 個別開口の入力バッファ1件分の書式エラー。
/// `parse_openings` が返すメッセージには不正箇所の文字列を含める。
fn parse_single_opening(entry: &str) -> Result<WallOpening, String> {
    let (dims, offset) = match entry.split_once('@') {
        Some((d, o)) => (d, Some(o)),
        None => (entry, None),
    };
    let (w_str, h_str) = dims
        .split_once(['x', 'X'])
        .ok_or_else(|| format!("不正な開口指定「{entry}」: '幅x高さ' 形式で入力してください"))?;
    let width: f64 = w_str
        .trim()
        .parse()
        .map_err(|_| format!("不正な幅「{}」: 数値ではありません", w_str.trim()))?;
    let height: f64 = h_str
        .trim()
        .parse()
        .map_err(|_| format!("不正な高さ「{}」: 数値ではありません", h_str.trim()))?;
    if !width.is_finite() || !height.is_finite() {
        return Err(format!(
            "開口寸法「{entry}」: 幅・高さは有限の数値で入力してください"
        ));
    }
    if width <= 0.0 || height <= 0.0 {
        return Err(format!(
            "開口寸法「{entry}」: 幅・高さは正の値で入力してください"
        ));
    }
    let offset = match offset {
        Some(o) => {
            let (x_str, z_str) = o
                .split_once(',')
                .ok_or_else(|| format!("不正な位置指定「{o}」: 'x,z' 形式で入力してください"))?;
            let x: f64 = x_str
                .trim()
                .parse()
                .map_err(|_| format!("不正な位置x「{}」: 数値ではありません", x_str.trim()))?;
            let z: f64 = z_str
                .trim()
                .parse()
                .map_err(|_| format!("不正な位置z「{}」: 数値ではありません", z_str.trim()))?;
            if !x.is_finite() || !z.is_finite() {
                return Err(format!(
                    "開口位置「{o}」: x・zは有限の数値で入力してください"
                ));
            }
            Some([x, z])
        }
        None => None,
    };
    Ok(WallOpening {
        width,
        height,
        offset,
    })
}

/// 個別開口入力バッファ（1行1開口または「,」区切り、`幅x高さ` / `幅x高さ@x,z`）を
/// パースする（egui 非依存の純関数）。
///
/// 開口の位置指定 `@x,z` 自体がカンマを含むため、単純な「,」split だけでは
/// 「幅x高さ」を含まないトークン（位置の z 座標）を直前のトークンへ結合することで
/// 「,」区切りの開口列と「@x,z」内の「,」を区別する。
pub fn parse_openings(s: &str) -> Result<Vec<WallOpening>, String> {
    let normalized = s.replace('\n', ",");
    let mut entries: Vec<String> = Vec::new();
    for token in normalized.split(',') {
        let token = token.trim();
        if token.is_empty() {
            continue;
        }
        if token.contains(['x', 'X']) {
            entries.push(token.to_string());
        } else {
            match entries.last_mut() {
                Some(last) => {
                    last.push(',');
                    last.push_str(token);
                }
                None => {
                    return Err(format!(
                        "不正な開口指定「{token}」: '幅x高さ' 形式で入力してください"
                    ));
                }
            }
        }
    }
    entries.iter().map(|e| parse_single_opening(e)).collect()
}

/// 個別開口リストを入力バッファ書式（1行1開口、`幅x高さ` または `幅x高さ@x,z`）へ
/// 整形する（`parse_openings` の逆変換）。既存値をフォームへ読み込む際に使用する。
pub fn format_openings(openings: &[WallOpening]) -> String {
    openings
        .iter()
        .map(|o| match o.offset {
            Some([x, z]) => format!("{}x{}@{},{}", o.width, o.height, x, z),
            None => format!("{}x{}", o.width, o.height),
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// 壁版の種別ラベル。
fn shape_label(plate: &WallPlate) -> &'static str {
    match plate.shape {
        WallPlateShape::Enclosed => "囲まれた",
        WallPlateShape::Attached { .. } => "取り付く",
    }
}

/// 耐震スリットの一覧表示（切れている辺の名前）。切れていなければ `None`。
///
/// 柱際はどちら側かを節点番号で示す。壁版は左右を持つが、図を見ずに「1 側／2 側」
/// とだけ書かれても利用者はどちらか判別できないためである。梁際は下辺・上辺と示す。
fn slit_label(plate: &WallPlate, model: &sepika_core::model::Model) -> Option<String> {
    if !plate.slit.any() {
        return None;
    }
    let faces = plate.column_face_nodes(model);
    let mut names: Vec<String> = (0..2)
        .filter(|&k| plate.slit.column_face[k])
        .map(|k| match faces {
            Some(nodes) => format!("柱際N{}", nodes[k].0),
            None => format!("柱際{}", k + 1),
        })
        .collect();
    for (k, name) in ["下辺", "上辺"].into_iter().enumerate() {
        if plate.slit.beam_face[k] {
            names.push(name.to_string());
        }
    }
    Some(format!("あり({})", names.join("・")))
}

/// 壁エレメントが生成されない理由（「解析要素」列のホバー）。
///
/// 生成の可否そのものは `Model::wall_plate_becomes_element` が単独で決める。ここは
/// **理由の言い換えだけ**を担い、可否の判定を組み立て直さない（同じ問いを 2 か所で
/// 実装すると、列の表示と実際の生成が食い違う）。
fn not_element_reason(plate: &WallPlate, model: &sepika_core::model::Model) -> &'static str {
    if plate.is_attached() {
        return "取り付く壁版（腰壁・垂壁・パラペット・自立壁）は解析要素にしません。\
                自重の分配と周辺部材への剛性算入は行います";
    }
    if !model
        .wall_regions
        .iter()
        .any(|r| r.wall_plate_ids.contains(&plate.id))
    {
        return "どの壁領域にも帰属していません。準備計算が構面を検出できていないか、\
                壁版が構面の平面から外れています。自重だけを持つ壁版になります";
    }
    if !model.wall_plate_covers_region(plate) {
        return "壁領域全体を覆う 4 節点ではありません（間柱で分割されている、\
                または壁領域の境界が 5 節点以上）。自重だけを持つ壁版になります";
    }
    "断面が割り当たっていません。板厚・材料が引けないため要素を組み立てられません"
}

/// 開口の要約文字列（一覧表示用）。
fn opening_summary(plate: &WallPlate) -> String {
    if plate.openings.is_empty() {
        if plate.opening_area > 0.0 {
            format!("{:.3e} mm²", plate.opening_area)
        } else {
            "―".to_string()
        }
    } else {
        format!(
            "{}個 Σ{:.3e} mm²",
            plate.openings.len(),
            plate.total_opening_area()
        )
    }
}

pub(crate) fn wall_section_selectable(
    model: &sepika_core::model::Model,
    section: &sepika_core::model::Section,
) -> bool {
    section.frame_use == Some(sepika_core::model::FrameSectionUse::Wall)
        && section.thickness.is_some_and(|t| t > 0.0)
        && !model.wall_section_uses_steel(section)
}

pub(crate) fn set_wall_plate_section(app: &mut App, id: WallPlateId, section: Option<SectionId>) {
    let becomes_element = |model: &sepika_core::model::Model| {
        model
            .wall_plate(id)
            .is_some_and(|plate| !plate.is_attached() && model.wall_plate_becomes_element(plate))
    };
    let before = becomes_element(&app.core.model);
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(SetWallPlateSection { id, section }),
    );
    if before != becomes_element(&app.core.model) {
        app.clear_generated_member_selection();
    }
}

pub(crate) fn run_wall_region_command(app: &mut App, command: Box<dyn sepika_edit::EditCommand>) {
    if app.core.scoped.undo.run(&mut app.core.model, command) {
        app.clear_geometry_selection();
        app.core.scoped.staleness.mark_edited();
    }
}

pub fn wall_plates_table(ui: &mut egui::Ui, app: &mut App) {
    ui.collapsing("間柱の自重・重力荷重の伝達先", |ui| {
        let posts: Vec<_> = app.core.model.posts().cloned().collect();
        for post in posts {
            let model = &app.core.model;
            let Some((a, b)) = model.secondary_member_end_points(&post) else {
                continue;
            };
            if (a[0] - b[0]).hypot(a[1] - b[1]) > sepika_core::geom::MEMBER_AXIS_TOL_MM {
                continue;
            }
            let lower = usize::from(a[2] > b[2]);
            let mut bottom_percent = post
                .valid_gravity_end_shares()
                .map(|r| r[lower] * 100.0)
                .unwrap_or(0.0);
            let mut chosen = None;
            ui.push_id(post.id, |ui| {
                ui.horizontal(|ui| {
                    ui.label(format!("{}（下端／上端）", post.name));
                    if post.valid_gravity_end_shares().is_none() {
                        ui.colored_label(crate::theme::ERROR_RED, "未指定・不正");
                    }
                    if ui.button("下端100%").clicked() {
                        chosen = Some(100.0);
                    }
                    if ui.button("上端100%").clicked() {
                        chosen = Some(0.0);
                    }
                    if ui.button("上下50%").clicked() {
                        chosen = Some(50.0);
                    }
                    ui.label("下端");
                    if ui
                        .add(
                            egui::DragValue::new(&mut bottom_percent)
                                .range(0.0..=100.0)
                                .suffix(" %"),
                        )
                        .changed()
                    {
                        chosen = Some(bottom_percent);
                    }
                });
            });
            if let Some(percent) = chosen {
                let mut shares = [0.0; 2];
                shares[lower] = percent / 100.0;
                shares[1 - lower] = 1.0 - shares[lower];
                app.core.scoped.undo.run(
                    &mut app.core.model,
                    Box::new(sepika_edit::SetPostGravityEndShares {
                        member: post.id,
                        shares: Some(shares),
                    }),
                );
                app.core.scoped.staleness.mark_edited();
            }
        }
    });
    ui.label(
        "壁版は、柱・梁が囲む鉛直構面内の版（囲まれた壁版）、または主架構・床領域に\
         取り付く版（取り付く壁版＝パラペット・腰壁・垂れ壁・自立壁）です。板厚と材料は\
         断面から決まり、断面が未割当の壁版は自重が 0 になります（解析前チェックが止めます）。\
         解析用の壁要素はモデルに保存せず、準備計算・解析の直前に壁版から生成します。",
    );
    ui.separator();

    ui.horizontal(|ui| {
        ui.label("複数開口の取り扱い(建物一律):");
        let current = app.core.model.multi_opening_mode;
        let combo = egui::ComboBox::from_id_salt("multi_opening_mode")
            .selected_text(multi_opening_mode_label(current))
            .show_ui(ui, |ui| {
                for mode in MULTI_OPENING_MODES {
                    if ui
                        .selectable_label(current == mode, multi_opening_mode_label(mode))
                        .clicked()
                        && current != mode
                    {
                        app.core.scoped.undo
                            .run(&mut app.core.model, Box::new(SetMultiOpeningMode { mode }));
                        app.core.scoped.staleness.mark_edited();
                    }
                }
            });
        combo
            .response
            .on_hover_text("自動判定は開口間距離 l が l<1.5h または l<1m のとき包絡開口とみなします(h: 包絡開口とした場合の高さ。RC規準「耐震壁の開口」)。");
    });
    ui.label(
        "このモードは剛性の開口低減・耐震壁判定・検定の開口評価に適用されます\
         （自重控除は常に実開口面積を用います）。",
    );
    ui.separator();

    wall_plates_list(ui, app);
    attrs_form(ui, app);
    add_enclosed_form(ui, app);
    ui.separator();
    ui.strong("間柱（二次部材）");
    ui.label(
        "間柱は解析要素ではなく、壁版から受けた荷重を柱・梁へ伝えます。端部支持条件「自由」は\
         片持ち間柱（基端支持・先端自由）を表します。配置すると壁版割当領域が再構築され、\
         境界が変わった領域の壁版は取り除かれます。",
    );
    crate::tables::secondary::secondary_member_placement_form(
        app,
        ui,
        sepika_core::model::SecondaryMemberKind::Post,
    );
    ui.add_space(4.0);
    crate::tables::secondary::secondary_member_list(
        app,
        ui,
        sepika_core::model::SecondaryMemberKind::Post,
    );
    add_attached_form(ui, app);
}

/// 壁版一覧。断面と取付き先（取り付く壁版のみ）はセル内で即時反映する。
fn wall_plates_list(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    ui.strong("壁版");
    if app.core.model.wall_plates.is_empty() {
        ui.label(
            "壁版がありません（下の「囲まれた壁版を追加」\
             「取り付く壁版を追加」で作ります）。",
        );
        return;
    }

    let mut pending_section: Vec<(WallPlateId, Option<SectionId>)> = Vec::new();
    let mut pending_extent: Vec<(WallPlateId, Option<[f64; 2]>)> = Vec::new();
    let mut pending_anchor: Vec<(WallPlateId, RegionAnchor)> = Vec::new();
    let mut pending_delete: Option<WallPlateId> = None;
    let node_ids: Vec<NodeId> = app.core.model.nodes.iter().map(|n| n.id).collect();
    let wall_sections: Vec<(SectionId, String)> = app
        .core
        .model
        .sections
        .iter()
        .filter(|sec| wall_section_selectable(&app.core.model, sec))
        .map(|sec| (sec.id, sec.display_name()))
        .collect();

    table_util::standard_table(
        ui,
        "wall_plates_tbl",
        &[
            Col::id(),
            Col::label("種別"),
            Col::label("解析要素").hover(
                "壁エレメント（耐震壁）が生成される壁版か。生成されない壁版は自重だけを持つ",
            ),
            Col::text("所属壁領域"),
            Col::text("境界 / 取付き先"),
            Col::text("断面"),
            Col::num("面積[m²]").hover("境界多角形の生の面積（開口・柱梁の内法による低減前）"),
            Col::text("開口"),
            Col::text("仕上げ・増打ち").hover(
                "壁の重さに加える面荷重。躯体の自重は断面から別に求める。増打ちは構造厚に含めないため剛性・耐力には算入しない",
            ),
            Col::label("スリット").hover(
                "縁を切った辺。切れている辺の部材へは剛性算入せず自重も伝えない。4 辺すべてが一体でなければ耐震壁として成立しない",
            ),
            Col::actions(),
        ],
        app.core.model.wall_plates.len(),
        |row| {
            let i = row.index();
            let plate = &app.core.model.wall_plates[i];
            row.col(|ui| {
                table_util::id_label(ui, plate.id.0);
            });
            row.col(|ui| {
                table_util::text_cell(ui, shape_label(plate));
            });
            row.col(|ui| {
                if app.core.model.wall_plate_becomes_element(plate) {
                    ui.label("壁エレメント").on_hover_text(
                        "壁領域全体を覆う 4 節点で断面も割り当たっているため、解析要素\
                         （耐震壁）を生成します",
                    );
                } else {
                    table_util::muted_cell(ui, "―", not_element_reason(plate, &app.core.model));
                }
            });
            row.col(|ui| {
                let owner = app
                    .core.model
                    .wall_regions
                    .iter()
                    .find(|r| r.wall_plate_ids.contains(&plate.id));
                match owner {
                    Some(r) if !r.name.is_empty() => table_util::text_cell(ui, &r.name),
                    Some(r) => table_util::text_cell(ui, &format!("#{}", r.id.0)),
                    None => table_util::muted_cell(
                        ui,
                        "―",
                        "どの壁領域からも参照されていません（取り付く壁版、または帰属なし）",
                    ),
                }
            });
            let resolved_extent = app.core.model.wall_plate_extent(plate);
            row.col(|ui| match &plate.shape {
                WallPlateShape::Enclosed => {
                    let s = app
                        .core
                        .model
                        .wall_plate_assignment_region(plate.id)
                        .and_then(|region| app.core.model.wall_assignment_region_nodes(region.id))
                        .map(|nodes| {
                            nodes
                                .iter()
                                .map(|n| n.0.to_string())
                                .collect::<Vec<_>>()
                                .join("-")
                        })
                        .unwrap_or_else(|| "―".to_string());
                    table_util::text_cell(ui, &s);
                }
                WallPlateShape::Attached { anchor, extent } => {
                    attached_anchor_cell(
                        ui,
                        plate.id,
                        *anchor,
                        *extent,
                        resolved_extent,
                        &node_ids,
                        &mut pending_extent,
                        &mut pending_anchor,
                    );
                }
            });
            row.col(|ui| {
                let label = app
                    .core.model
                    .wall_plate_section(plate)
                    .map(|sec| sec.display_name())
                    .unwrap_or_else(|| "―".to_string());
                table_util::cell_combo(ui, ("wall_plate_section", plate.id.0), &label, |ui| {
                    if ui.selectable_label(plate.section.is_none(), "―").clicked()
                        && plate.section.is_some()
                    {
                        pending_section.push((plate.id, None));
                    }
                    for (sid, name) in &wall_sections {
                        if ui
                            .selectable_label(plate.section == Some(*sid), name)
                            .clicked()
                            && plate.section != Some(*sid)
                        {
                            pending_section.push((plate.id, Some(*sid)));
                        }
                    }
                });
            });
            row.col(|ui| {
                ui.label(format!("{:.2}", plate.area(&app.core.model) / 1.0e6));
            });
            row.col(|ui| {
                table_util::text_cell(ui, &opening_summary(plate));
            });
            row.col(|ui| {
                let s = plate
                    .loads
                    .iter()
                    .map(|l| {
                        format!("{} {:.2}kN/m²", l.kind, to_display::area_load_kn_per_m2(l.value))
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
                if s.is_empty() {
                    table_util::muted_cell(ui, "―", "仕上げ・増打ちの面荷重が登録されていません");
                } else {
                    table_util::text_cell(ui, &s);
                }
            });
            row.col(|ui| {
                if plate.is_attached() {
                    table_util::muted_cell(
                        ui,
                        "―",
                        "取り付く壁版（腰壁・垂れ壁・パラペット・自立壁）は、\
                         柱・梁と接する 4 辺を持たないため耐震スリットの指定はありません",
                    );
                } else {
                    match slit_label(plate, &app.core.model) {
                        Some(label) => {
                            ui.label(label);
                        }
                        None => table_util::text_cell(ui, "なし"),
                    }
                }
            });
            row.col(|ui| {
                if table_util::delete_cell(ui, "この壁版を削除", None) {
                    pending_delete = Some(plate.id);
                }
            });
        },
    );

    let had_pending = !pending_section.is_empty()
        || !pending_extent.is_empty()
        || !pending_anchor.is_empty()
        || pending_delete.is_some();
    for (id, section) in pending_section {
        set_wall_plate_section(app, id, section);
    }
    for (id, extent) in pending_extent {
        app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(SetAttachedWallPlateExtent { id, extent }),
        );
    }
    for (id, anchor) in pending_anchor {
        app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(SetAttachedWallPlateAnchor { id, anchor }),
        );
    }
    if let Some(id) = pending_delete {
        app.core
            .scoped
            .undo
            .run(&mut app.core.model, Box::new(DeleteWallPlate { id }));
        app.clear_geometry_selection();
        app.ui.scoped.wall_plate_draft.target = None;
        app.ui.scoped.wall_plate_draft.synced_for = None;
    }
    if had_pending {
        app.core.scoped.staleness.mark_edited();
    }
}

/// 取り付く壁版の取付き先・立ち上がり高さのセル（一覧内で即時反映）。
/// 床板の `slabs::attached_boundary_cell` と同じ流儀。
#[allow(clippy::too_many_arguments)]
fn attached_anchor_cell(
    ui: &mut egui::Ui,
    id: WallPlateId,
    anchor: RegionAnchor,
    extent: Option<[f64; 2]>,
    resolved_extent: Option<[f64; 2]>,
    node_ids: &[NodeId],
    pending_extent: &mut Vec<(WallPlateId, Option<[f64; 2]>)>,
    pending_anchor: &mut Vec<(WallPlateId, RegionAnchor)>,
) {
    ui.horizontal(|ui| {
        match anchor {
            RegionAnchor::Line {
                nodes,
                span,
                transfer,
            } => {
                for k in 0..2 {
                    let mut sel = nodes[k];
                    egui::ComboBox::from_id_salt(("wp_anc", id.0, k))
                        .selected_text(format!("N{}", sel.0))
                        .show_ui(ui, |ui| {
                            for &nid in node_ids {
                                ui.selectable_value(&mut sel, nid, format!("N{}", nid.0));
                            }
                        });
                    if sel != nodes[k] && sel != nodes[1 - k] {
                        let mut n = nodes;
                        n[k] = sel;
                        pending_anchor.push((
                            id,
                            RegionAnchor::Line {
                                nodes: n,
                                span,
                                transfer,
                            },
                        ));
                    }
                }
                ui.label("区間:");
                let mut s = span;
                ui.add(egui::DragValue::new(&mut s[0]).range(0.0..=1.0).speed(0.01));
                ui.label("〜");
                ui.add(egui::DragValue::new(&mut s[1]).range(0.0..=1.0).speed(0.01));
                if s != span && sepika_core::model::span_is_valid(s) {
                    pending_anchor.push((
                        id,
                        RegionAnchor::Line {
                            nodes,
                            span: s,
                            transfer,
                        },
                    ));
                }
                let mut t = transfer;
                egui::ComboBox::from_id_salt(("wp_tr", id.0))
                    .selected_text(transfer_label(transfer))
                    .show_ui(ui, |ui| {
                        for cand in [LoadTransfer::Anchor, LoadTransfer::Columns] {
                            ui.selectable_value(&mut t, cand, transfer_label(cand));
                        }
                    });
                if t != transfer {
                    pending_anchor.push((
                        id,
                        RegionAnchor::Line {
                            nodes,
                            span,
                            transfer: t,
                        },
                    ));
                }
            }
            RegionAnchor::FloorRegion { nodes } => {
                ui.label("自立(始点/終点):");
                for k in 0..2 {
                    let mut sel = nodes[k];
                    egui::ComboBox::from_id_salt(("wp_fr_n", id.0, k))
                        .selected_text(format!("N{}", sel.0))
                        .show_ui(ui, |ui| {
                            for &nid in node_ids {
                                ui.selectable_value(&mut sel, nid, format!("N{}", nid.0));
                            }
                        });
                    if sel != nodes[k] && sel != nodes[1 - k] {
                        let mut n = nodes;
                        n[k] = sel;
                        pending_anchor.push((id, RegionAnchor::FloorRegion { nodes: n }));
                    }
                }
            }
            RegionAnchor::Point(_) => {
                ui.label("(未対応の取付き先)");
            }
        }
        height_cell(ui, id, anchor, extent, resolved_extent, pending_extent);
    });
}

/// 立ち上がり高さの入力欄。
///
/// 自立壁だけは「階高」（`extent = None`）を選べる。階高は設計中に何度も変わるので、
/// 全高の壁を絶対寸法で書くと変更に追随せず、上階との間に隙間が残るためである。
/// 取付き線の壁版で階高を許すと、階高分の腰壁せいが取付き先の梁へ丸ごと算入されて
/// 剛性を過大に見るので、チェックボックス自体を出さない
/// （`WallPlateShape::Attached` のドキュメント）。
fn height_cell(
    ui: &mut egui::Ui,
    id: WallPlateId,
    anchor: RegionAnchor,
    extent: Option<[f64; 2]>,
    resolved_extent: Option<[f64; 2]>,
    pending_extent: &mut Vec<(WallPlateId, Option<[f64; 2]>)>,
) {
    ui.label("高さ:");
    if matches!(anchor, RegionAnchor::FloorRegion { .. }) {
        let mut story_height = extent.is_none();
        if ui
            .checkbox(&mut story_height, "階高")
            .on_hover_text("壁の下端から直上の階レベルまでを高さにする。階高を変えても追随する")
            .changed()
        {
            let seed = resolved_extent.unwrap_or([0.0, 0.0]);
            pending_extent.push((id, (!story_height).then_some(seed)));
        }
        if story_height {
            match resolved_extent {
                Some(e) => {
                    ui.label(format!("{:.0} mm", e[0]));
                }
                None => {
                    ui.colored_label(crate::theme::WARN_TEXT, "階高が引けません");
                }
            }
            return;
        }
    }
    let Some(mut e) = extent else {
        return;
    };
    let before = e;
    ui.add(egui::DragValue::new(&mut e[0]).suffix(" mm"));
    ui.add(egui::DragValue::new(&mut e[1]).suffix(" mm"));
    if e != before && e[0].is_finite() && e[1].is_finite() {
        pending_extent.push((id, Some(e)));
    }
}

/// 仕上げ・増打ちの面荷重 [kN/m²] の入力を読む。空欄は 0、数値でなければ `None`。
fn parse_area_load_kn_per_m2(text: &str) -> Option<f64> {
    let t = text.trim();
    if t.is_empty() {
        return Some(0.0);
    }
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn transfer_label(t: LoadTransfer) -> &'static str {
    match t {
        LoadTransfer::Anchor => "取付き線へ分布",
        LoadTransfer::Columns => "両端の柱へ集中",
    }
}

/// 開口・耐震スリットの編集フォーム（対象を選び、「適用」で 1 コマンド発行）。
fn attrs_form(ui: &mut egui::Ui, app: &mut App) {
    ui.separator();
    ui.strong("開口・耐震スリットを設定");

    if app.core.model.wall_plates.is_empty() {
        return;
    }

    let plate_ids: Vec<WallPlateId> = app.core.model.wall_plates.iter().map(|p| p.id).collect();
    if app
        .ui
        .scoped
        .wall_plate_draft
        .target
        .is_some_and(|t| !plate_ids.contains(&t))
    {
        app.ui.scoped.wall_plate_draft.target = None;
        app.ui.scoped.wall_plate_draft.synced_for = None;
    }

    ui.horizontal(|ui| {
        ui.label("対象の壁版:");
        let text = app
            .ui
            .scoped
            .wall_plate_draft
            .target
            .map(|p| format!("壁版#{}", p.0))
            .unwrap_or_else(|| "―".to_string());
        egui::ComboBox::from_id_salt("wall_plate_target")
            .selected_text(text)
            .show_ui(ui, |ui| {
                for &pid in &plate_ids {
                    let kind = app
                        .core
                        .model
                        .wall_plate(pid)
                        .map(shape_label)
                        .unwrap_or_default();
                    if ui
                        .selectable_label(
                            app.ui.scoped.wall_plate_draft.target == Some(pid),
                            format!("壁版#{}（{kind}）", pid.0),
                        )
                        .clicked()
                    {
                        app.ui.scoped.wall_plate_draft.target = Some(pid);
                    }
                }
            });
    });

    let current_src = app
        .ui
        .scoped
        .wall_plate_draft
        .target
        .and_then(|id| app.core.model.wall_plate(id))
        .map(|plate| (plate.src_wall_detailing_confirmed, plate.src_steel_plate));
    if app.ui.scoped.wall_plate_draft.target != app.ui.scoped.wall_plate_draft.synced_for
        || current_src != app.ui.scoped.wall_plate_draft.src_saved
    {
        if let Some(plate) = app
            .ui
            .scoped
            .wall_plate_draft
            .target
            .and_then(|pid| app.core.model.wall_plate(pid))
        {
            let (area, weight, slit) = (plate.opening_area, plate.opening_weight, plate.slit);
            app.ui.scoped.wall_plate_draft.opening_area = area.to_string();
            app.ui.scoped.wall_plate_draft.opening_weight = weight.to_string();
            app.ui.scoped.wall_plate_draft.slit = slit;
            app.ui.scoped.wall_plate_draft.self_weight_shares = plate.self_weight_shares.clone();
            app.ui.scoped.wall_plate_draft.dl_support = plate.dl_support;
            let draft = &mut app.ui.scoped.wall_plate_draft;
            draft.src_saved = current_src;
            draft.src_wall_detailing_confirmed = plate.src_wall_detailing_confirmed;
            draft.src_steel_enabled = plate.src_steel_plate.is_some();
            draft.src_steel_material = plate.src_steel_plate.map(|steel| steel.material);
            draft.src_steel_thickness_mm = plate
                .src_steel_plate
                .map_or_else(String::new, |steel| steel.thickness_mm.to_string());
            draft.src_steel_transfer_confirmed = plate
                .src_steel_plate
                .is_some_and(|steel| steel.force_transfer_confirmed);
            app.ui.scoped.wall_plate_draft.openings = format_openings(&plate.openings);
            app.ui.scoped.wall_plate_draft.loads = plate
                .loads
                .iter()
                .cloned()
                .map(WallAreaLoadDraft::new)
                .collect();
            app.ui.scoped.wall_plate_draft.synced_for = app.ui.scoped.wall_plate_draft.target;
        }
    }

    let Some(target) = app.ui.scoped.wall_plate_draft.target else {
        ui.label("編集する壁版を選んでください。");
        return;
    };
    let is_attached = app
        .core
        .model
        .wall_plate(target)
        .is_some_and(|p| p.is_attached());
    let src_support = app
        .core
        .model
        .wall_plate_assignment_region(target)
        .is_some_and(|region| {
            region.boundary.iter().any(|edge| {
                let sepika_core::model::SupportMemberId::Primary(id) = edge.support else {
                    return false;
                };
                matches!(
                    app.core
                        .model
                        .element(id)
                        .and_then(|member| app.core.model.element_section(member))
                        .and_then(|section| section.shape.as_ref()),
                    Some(
                        sepika_core::section_shape::SectionShape::SrcColumnRect { .. }
                            | sepika_core::section_shape::SectionShape::SrcBeamRect { .. }
                    )
                )
            })
        });
    let draft = &mut app.ui.scoped.wall_plate_draft;
    let show_src = !is_attached
        && (draft.src_wall_detailing_confirmed || draft.src_steel_enabled || src_support);
    let parsed_src_steel = if show_src {
        ui.collapsing("SRC耐震壁", |ui| {
            if ui
                .checkbox(&mut draft.src_steel_enabled, "内法全体・壁厚中央に鋼板1枚")
                .changed()
            {
                draft.src_wall_detailing_confirmed = false;
                draft.src_steel_transfer_confirmed = false;
            }
            if draft.src_steel_enabled {
                let original_material = draft.src_steel_material;
                egui::ComboBox::from_id_salt("src_wall_steel_material")
                    .selected_text(
                        draft
                            .src_steel_material
                            .and_then(|id| app.core.model.materials.get(id.index()))
                            .map_or("未割当", |m| m.name.as_str()),
                    )
                    .show_ui(ui, |ui| {
                        for material in app
                            .core
                            .model
                            .materials
                            .iter()
                            .filter(|m| m.category == MaterialCategory::Steel)
                        {
                            ui.selectable_value(
                                &mut draft.src_steel_material,
                                Some(material.id),
                                &material.name,
                            );
                        }
                    });
                let thickness_changed = ui
                    .horizontal(|ui| {
                        ui.label("鋼板厚 [mm]");
                        ui.text_edit_singleline(&mut draft.src_steel_thickness_mm)
                            .changed()
                    })
                    .inner;
                if draft.src_steel_material != original_material || thickness_changed {
                    draft.src_steel_transfer_confirmed = false;
                }
                if thickness_changed {
                    draft.src_wall_detailing_confirmed = false;
                }
                ui.checkbox(
                    &mut draft.src_steel_transfer_confirmed,
                    "コンクリート・周辺SRC鉄骨との一体性と軸力・曲げ・せん断の伝達を確認済み",
                );
            }
            ui.checkbox(
                &mut draft.src_wall_detailing_confirmed,
                if draft.src_steel_enabled {
                    "壁筋の周辺定着・径・間隔と鋼板両側の配筋・かぶりを確認済み"
                } else {
                    "壁筋の周辺定着・径・間隔・複筋配置を確認済み"
                },
            );
        });
        if draft.src_steel_enabled {
            let thickness = draft
                .src_steel_thickness_mm
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|t| t.is_finite() && *t > 0.0);
            match (thickness, draft.src_steel_material) {
                (Some(thickness_mm), Some(material)) => Ok(Some(SrcWallSteelPlate {
                    thickness_mm,
                    material,
                    force_transfer_confirmed: draft.src_steel_transfer_confirmed,
                })),
                _ => {
                    ui.colored_label(
                        crate::theme::ERROR_RED,
                        "内蔵鋼板の材料と正の板厚を入力してください",
                    );
                    Err(())
                }
            }
        } else {
            Ok(None)
        }
    } else {
        Ok(None)
    };

    if !is_attached {
        use sepika_core::model::WallDlSupport;
        egui::ComboBox::from_id_salt("wall_dl_support")
            .selected_text(match app.ui.scoped.wall_plate_draft.dl_support {
                None => "任意辺負担率",
                Some(WallDlSupport::LowerBeam) => "下梁全量",
                Some(WallDlSupport::UpperBeam) => "上梁全量",
                Some(WallDlSupport::HeightMidpoint) => "高さ中央の実体積切断",
            })
            .show_ui(ui, |ui| {
                let mode = &mut app.ui.scoped.wall_plate_draft.dl_support;
                ui.selectable_value(mode, None, "任意辺負担率");
                ui.selectable_value(mode, Some(WallDlSupport::LowerBeam), "下梁全量");
                ui.selectable_value(mode, Some(WallDlSupport::UpperBeam), "上梁全量");
                ui.selectable_value(
                    mode,
                    Some(WallDlSupport::HeightMidpoint),
                    "高さ中央の実体積切断",
                );
            });
        if app.ui.scoped.wall_plate_draft.dl_support.is_some() {
            app.ui.scoped.wall_plate_draft.self_weight_shares.clear();
        }
    }
    if let Some(plate) = app.core.model.wall_plate(target) {
        match app.core.model.wall_weight(plate) {
            Ok(w) => {
                ui.label(format!(
                    "総量：設計 {:.3} kN／物理質量相当 {:.3} kN",
                    w.totals.design_n / 1000.0,
                    w.totals.physical_n / 1000.0
                ));
                if let Some(reason) = w.partition_issue {
                    ui.colored_label(crate::theme::ERROR_RED, format!("階配分未算定：{reason}"));
                } else {
                    ui.label("階重量は床レベル中央の実領域から独立集計します。");
                }
            }
            Err(e) => {
                ui.colored_label(crate::theme::ERROR_RED, e);
            }
        }
    }
    if let Some(plate) = app.core.model.wall_plate(target) {
        if let Some(boundary) = plate
            .boundary_nodes(&app.core.model)
            .filter(|_| app.ui.scoped.wall_plate_draft.dl_support.is_none())
        {
            ui.label("自重の支持先：各辺の負担率を合計 100% で指定してください。");
            ui.label("囲まれた壁版のDL支持先へ適用します。階重量は別に水平帯で算定します。");
            let shares = &mut app.ui.scoped.wall_plate_draft.self_weight_shares;
            shares.resize(boundary.len(), 0.0);
            for (i, ratio) in shares.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!(
                        "節点 {} → {}",
                        boundary[i].0,
                        boundary[(i + 1) % boundary.len()].0
                    ));
                    let mut percent = *ratio * 100.0;
                    if ui
                        .add(
                            egui::DragValue::new(&mut percent)
                                .range(0.0..=100.0)
                                .suffix(" %"),
                        )
                        .changed()
                    {
                        *ratio = percent / 100.0;
                    }
                });
            }
            let sum = shares.iter().sum::<f64>();
            if (sum - 1.0).abs() > 1e-9 {
                ui.colored_label(crate::theme::ERROR_RED, format!("負担率の合計 {:.3}%：この壁が解析要素にならない場合、解析前チェックで止まります。", sum * 100.0));
            }
        }
    }

    ui.horizontal(|ui| {
        ui.label("開口面積[mm²]:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.wall_plate_draft.opening_area)
                .desired_width(90.0),
        );
        ui.label("開口部重量[N]:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.wall_plate_draft.opening_weight)
                .desired_width(90.0),
        );
    });

    ui.label("仕上げ・増打ち:");
    let mut remove_load = None;
    for (index, load) in app.ui.scoped.wall_plate_draft.loads.iter_mut().enumerate() {
        ui.push_id(("wall_area_load", index), |ui| {
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut load.kind).desired_width(80.0));
                ui.add(egui::TextEdit::singleline(&mut load.value).desired_width(100.0));
                ui.label("kN/m²");
                if ui.button("削除").clicked() {
                    remove_load = Some(index);
                }
            });
        });
    }
    if let Some(index) = remove_load {
        app.ui.scoped.wall_plate_draft.loads.remove(index);
    }
    if ui
        .button("+ 面荷重を追加")
        .on_hover_text("躯体の自重とは別に加える面荷重です。増打ちは剛性・耐力には算入しません。")
        .clicked()
    {
        app.ui
            .scoped
            .wall_plate_draft
            .loads
            .push(WallAreaLoadDraft::new(AreaLoad {
                kind: "仕上げ".to_string(),
                value: 0.0,
            }));
    }

    if !is_attached {
        let quad = app
            .core
            .model
            .wall_plate(target)
            .is_some_and(|p| p.has_quad_boundary(&app.core.model));
        let faces = app
            .core
            .model
            .wall_plate(target)
            .and_then(|p| p.column_face_nodes(&app.core.model));
        ui.horizontal(|ui| {
            ui.label("耐震スリット:");
            ui.add_enabled_ui(quad, |ui| {
                for k in 0..2 {
                    let label = match faces {
                        Some(nodes) => format!("柱際 N{}", nodes[k].0),
                        None => format!("柱際 {}", k + 1),
                    };
                    ui.checkbox(
                        &mut app.ui.scoped.wall_plate_draft.slit.column_face[k],
                        label,
                    )
                    .on_hover_text(
                        "その柱との縁を切ります。切れている側へは袖壁として剛性算入しません",
                    );
                }
                for (k, label) in ["下辺", "上辺"].into_iter().enumerate() {
                    ui.checkbox(&mut app.ui.scoped.wall_plate_draft.slit.beam_face[k], label)
                        .on_hover_text(
                            "その梁との縁を切ります。切れている側へは腰壁・垂れ壁として\
                             剛性算入せず、自重も伝えません",
                        );
                }
            });
        });
        if !quad {
            ui.label(
                egui::RichText::new(
                    "耐震スリットは境界が 4 節点の壁版でのみ指定できます\
                     （辺が柱際か梁際かを決められないため）。",
                )
                .color(crate::theme::UI_MUTED)
                .small(),
            );
        }
        ui.label(
            egui::RichText::new(
                "三方スリットは柱際 2 辺と上下いずれか 1 辺、完全スリットは 4 辺を切った状態です。\
                 4 辺すべてが一体でなければ耐震壁として成立しません。",
            )
            .color(crate::theme::UI_MUTED)
            .small(),
        );
    }

    ui.label("個別開口（任意・耐震壁判定/剛性計算の複数開口寸法）:");
    ui.add(
        egui::TextEdit::multiline(&mut app.ui.scoped.wall_plate_draft.openings)
            .desired_rows(3)
            .desired_width(320.0)
            .hint_text(
                "幅x高さ または 幅x高さ@x,z（位置指定）\n\
                 複数開口は改行または「,」区切りで入力\n\
                 例: 1000x2000, 800x900@3000,500",
            ),
    )
    .on_hover_text(
        "1行1開口または「,」区切りで '幅x高さ' もしくは位置付き '幅x高さ@x,z' を入力します。\
         空欄の場合は開口面積[mm²]の入力値がそのまま使われます。",
    );

    let parsed_openings = parse_openings(&app.ui.scoped.wall_plate_draft.openings);
    match &parsed_openings {
        Ok(openings) if !openings.is_empty() => {
            let sum_area: f64 = openings.iter().map(WallOpening::area).sum();
            ui.label(format!(
                "個別開口 {}個 Σ{:.2e} mm²（開口面積[mm²]の入力値は無視され、\
                 個別開口の面積和が優先されます）",
                openings.len(),
                sum_area
            ));
        }
        Ok(_) => {}
        Err(e) => {
            ui.colored_label(
                crate::theme::ERROR_RED,
                format!("個別開口の書式エラー: {e}"),
            );
        }
    }

    let parsed_area = app
        .ui
        .scoped
        .wall_plate_draft
        .opening_area
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite());
    let parsed_weight = app
        .ui
        .scoped
        .wall_plate_draft
        .opening_weight
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite());
    let parsed_loads: Option<Vec<_>> = app
        .ui
        .scoped
        .wall_plate_draft
        .loads
        .iter()
        .map(WallAreaLoadDraft::parsed)
        .collect();
    if parsed_loads.is_none() {
        ui.colored_label(
            crate::theme::ERROR_RED,
            "仕上げ・増打ちの面荷重は数値で入力してください（空欄は 0）",
        );
    }
    if parsed_area.is_none() || parsed_weight.is_none() {
        ui.colored_label(
            crate::theme::ERROR_RED,
            "開口面積・開口部重量は有限の数値で入力してください",
        );
    }
    let can_apply = parsed_area.is_some()
        && parsed_weight.is_some()
        && parsed_openings.is_ok()
        && parsed_loads.is_some()
        && parsed_src_steel.is_ok();
    if ui
        .add_enabled(can_apply, egui::Button::new("✔ 適用"))
        .on_hover_text("選択した壁版に開口・スリットを設定します（undo可）")
        .clicked()
    {
        if let (Some(opening_area), Some(opening_weight), Ok(openings), Some(loads)) =
            (parsed_area, parsed_weight, parsed_openings, parsed_loads)
        {
            let slit = if is_attached {
                app.core
                    .model
                    .wall_plate(target)
                    .map(|p| p.slit)
                    .unwrap_or_default()
            } else {
                app.ui.scoped.wall_plate_draft.slit
            };
            app.core.scoped.undo.run(
                &mut app.core.model,
                Box::new(SetWallPlateAttrs {
                    src_wall_detailing_confirmed: show_src
                        && app.ui.scoped.wall_plate_draft.src_wall_detailing_confirmed,
                    src_steel_plate: parsed_src_steel.expect("適用前に入力検証済み"),
                    dl_support: app.ui.scoped.wall_plate_draft.dl_support,
                    self_weight_shares: app.ui.scoped.wall_plate_draft.self_weight_shares.clone(),
                    id: target,
                    opening_area,
                    opening_weight,
                    openings,
                    loads,
                    slit,
                }),
            );
            app.core.scoped.staleness.mark_edited();
        }
    }
}

/// 柱・梁で囲まれた壁版の追加フォーム。
///
/// 壁版割当領域の一覧と、未設定／版なし領域への割当・版なし・未設定操作。
///
/// 割当領域は柱・梁・間柱から準備計算が作る派生データで、利用者はそこへ壁版を
/// 割り当てる。境界を節点で直接指定する経路は持たない（ADR 0018）。
fn add_enclosed_form(ui: &mut egui::Ui, app: &mut App) {
    ui.separator();
    ui.strong("壁版割当領域へ壁版を割り当てる（柱・梁・間柱で囲まれた領域）");
    ui.label(
        "壁版割当領域は準備計算が支持部材から作ります。未設定・版なしの領域へ壁版を\
         割り当て、割当済みの領域は版なし・未設定へ戻せます。",
    );

    ui.horizontal(|ui| {
        ui.label("割り当てる断面:");
        let resolved = app
            .ui
            .scoped
            .wall_plate_draft
            .add_enclosed_section
            .and_then(|sid| app.core.model.sections.get(sid.index()))
            .filter(|sec| wall_section_selectable(&app.core.model, sec));
        if resolved.is_none() {
            app.ui.scoped.wall_plate_draft.add_enclosed_section = None;
        }
        let label = resolved
            .map(|sec| sec.display_name())
            .unwrap_or_else(|| "―".to_string());
        egui::ComboBox::from_id_salt("wp_add_enclosed_section")
            .selected_text(label)
            .show_ui(ui, |ui| {
                ui.selectable_value(
                    &mut app.ui.scoped.wall_plate_draft.add_enclosed_section,
                    None,
                    "―",
                );
                for sec in &app.core.model.sections {
                    if wall_section_selectable(&app.core.model, sec) {
                        ui.selectable_value(
                            &mut app.ui.scoped.wall_plate_draft.add_enclosed_section,
                            Some(sec.id),
                            sec.display_name(),
                        );
                    }
                }
            });
    })
    .response
    .on_hover_text("壁の板厚と自重は断面から決まります。断面が未割当の壁版は自重が 0 になります");

    struct RegionRow {
        id: WallPlateAssignmentRegionId,
        assignment: PlateAssignment<WallPlateId>,
        vertices: usize,
    }
    let rows: Vec<RegionRow> = app
        .core
        .model
        .wall_assignment_regions
        .regions
        .iter()
        .map(|region| RegionRow {
            id: region.id,
            assignment: region.assignment,
            vertices: app
                .core
                .model
                .wall_assignment_region_coords(region.id)
                .map(|n| n.len())
                .unwrap_or(0),
        })
        .collect();

    if rows.is_empty() {
        ui.label("壁版割当領域がありません。間柱の「配置領域の候補を追加」で、準備計算をせずに候補を追加できます。");
        return;
    }

    let mut action: Option<Box<dyn sepika_edit::EditCommand>> = None;
    egui::Grid::new("wp_assignment_regions")
        .striped(true)
        .show(ui, |ui| {
            ui.strong("領域");
            ui.strong("状態");
            ui.strong("境界");
            ui.strong("操作");
            ui.end_row();
            for row in &rows {
                ui.label(format!("#{}", row.id.0));
                match row.assignment {
                    PlateAssignment::Unset => ui.label("未設定"),
                    PlateAssignment::NoPlate => ui.label("版なし"),
                    PlateAssignment::Plate(pid) => ui.label(format!("壁版 N{}", pid.0)),
                };
                ui.label(format!("{} 頂点", row.vertices));
                ui.horizontal(|ui| match row.assignment {
                    PlateAssignment::Plate(_) => {
                        if ui.button("版なし").clicked() {
                            action = Some(Box::new(SetWallPlateRegionNoPlate { region: row.id }));
                        }
                        if ui.button("未設定へ").clicked() {
                            action = Some(Box::new(UnsetWallPlateRegion { region: row.id }));
                        }
                    }
                    PlateAssignment::Unset | PlateAssignment::NoPlate => {
                        let enabled = row.vertices >= 3;
                        if ui
                            .add_enabled(enabled, egui::Button::new("割当"))
                            .on_hover_text("この領域へ壁版を割り当てます")
                            .clicked()
                        {
                            action = Some(Box::new(AssignWallPlateToRegion {
                                region: row.id,
                                section: app.ui.scoped.wall_plate_draft.add_enclosed_section,
                                opening_area: 0.0,
                                opening_weight: 0.0,
                            }));
                        }
                    }
                });
                ui.end_row();
            }
        });
    if let Some(command) = action {
        run_wall_region_command(app, command);
    }
}

/// 取り付く壁版（パラペット・腰壁・垂れ壁・自立壁）の追加フォーム。
///
/// 主架構に囲まれない壁版は、囲まれた壁版と違って境界を節点で描けない。
/// 取付き先（大梁・柱頭の 2 節点、または床領域＋壁自身の始終点）と
/// 立ち上がり高さで作る。高さの符号は鉛直上向きが正で、負なら垂れ壁になる。
fn add_attached_form(ui: &mut egui::Ui, app: &mut App) {
    ui.separator();
    ui.strong("取り付く壁版を追加（パラペット・腰壁・垂れ壁・自立壁）");
    ui.label(
        "主架構に囲まれない壁版です。取付き先と立ち上がり高さで作ります。高さは鉛直上向きが正で、\
         負の値にすると垂れ壁（下向きの張り出し）になります。",
    );

    if app.core.model.nodes.len() < 2 {
        ui.label("取り付く壁版を追加するには節点が2つ以上必要です");
        return;
    }

    ui.horizontal(|ui| {
        ui.label("取付き先:");
        ui.selectable_value(
            &mut app.ui.scoped.wall_plate_draft.add_to_floor_region,
            false,
            "線（大梁・柱頭）",
        );
        ui.selectable_value(
            &mut app.ui.scoped.wall_plate_draft.add_to_floor_region,
            true,
            "床領域（自立壁）",
        )
        .on_hover_text(
            "床の上に立つ間仕切り等。自重は壁が載っている床領域（位置から都度解決）の床板へ等価な面荷重としてならします",
        );
    });

    let node_ids: Vec<NodeId> = app.core.model.nodes.iter().map(|n| n.id).collect();
    let to_region = app.ui.scoped.wall_plate_draft.add_to_floor_region;

    if to_region {
        if app.core.model.floor_regions.is_empty() {
            ui.label("床領域がありません（準備計算を実行すると主架構から生成されます）");
            return;
        }
        ui.label(
            "荷重は壁が載っている床領域の床板へ等価な面荷重としてならします（床領域をまたぐ壁は\
             境界で分割して配ります）。荷重を流せる床の上に無い壁は解析前チェックが止めます。",
        );
    }

    ui.horizontal(|ui| {
        let label = if to_region {
            ["壁の始点:", "壁の終点:"]
        } else {
            ["節点1:", "節点2:"]
        };
        for (k, text_label) in label.iter().enumerate() {
            ui.label(*text_label);
            let text = app.ui.scoped.wall_plate_draft.add_nodes[k]
                .map(|n| format!("N{}", n.0))
                .unwrap_or_else(|| "―".to_string());
            egui::ComboBox::from_id_salt(("wp_add_node", k))
                .selected_text(text)
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut app.ui.scoped.wall_plate_draft.add_nodes[k],
                        None,
                        "―",
                    );
                    for &nid in &node_ids {
                        ui.selectable_value(
                            &mut app.ui.scoped.wall_plate_draft.add_nodes[k],
                            Some(nid),
                            format!("N{}", nid.0),
                        );
                    }
                });
        }
    });

    let use_story_height = to_region && app.ui.scoped.wall_plate_draft.add_story_height;
    ui.horizontal(|ui| {
        if to_region {
            ui.checkbox(
                &mut app.ui.scoped.wall_plate_draft.add_story_height,
                "高さは階高",
            )
            .on_hover_text("壁の下端から直上の階レベルまでを高さにする。階高を変えても追随する");
        }
        ui.add_enabled_ui(!use_story_height, |ui| {
            ui.label("立ち上がり高さ 始端側 [mm]:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.wall_plate_draft.add_extent[0])
                    .desired_width(70.0),
            );
            ui.label("終端側 [mm]:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.wall_plate_draft.add_extent[1])
                    .desired_width(70.0),
            );
        });
    });

    if !to_region {
        ui.horizontal(|ui| {
            ui.label("荷重の出口:");
            ui.selectable_value(
                &mut app.ui.scoped.wall_plate_draft.add_transfer,
                LoadTransfer::Anchor,
                transfer_label(LoadTransfer::Anchor),
            );
            ui.selectable_value(
                &mut app.ui.scoped.wall_plate_draft.add_transfer,
                LoadTransfer::Columns,
                transfer_label(LoadTransfer::Columns),
            );
        });
        ui.horizontal(|ui| {
            ui.label("取付き線の区間 [0, 1]（既定は全長）:");
            ui.add(
                egui::DragValue::new(&mut app.ui.scoped.wall_plate_draft.add_span[0])
                    .range(0.0..=1.0)
                    .speed(0.01),
            );
            ui.label("〜");
            ui.add(
                egui::DragValue::new(&mut app.ui.scoped.wall_plate_draft.add_span[1])
                    .range(0.0..=1.0)
                    .speed(0.01),
            );
        });
    }

    ui.horizontal(|ui| {
        ui.label("断面:");
        let resolved = app
            .ui
            .scoped
            .wall_plate_draft
            .add_section
            .and_then(|sid| app.core.model.sections.get(sid.index()))
            .filter(|sec| wall_section_selectable(&app.core.model, sec));
        if resolved.is_none() {
            app.ui.scoped.wall_plate_draft.add_section = None;
        }
        let label = resolved
            .map(|sec| sec.display_name())
            .unwrap_or_else(|| "―".to_string());
        egui::ComboBox::from_id_salt("wp_add_section")
            .selected_text(label)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut app.ui.scoped.wall_plate_draft.add_section, None, "―");
                for sec in &app.core.model.sections {
                    if wall_section_selectable(&app.core.model, sec) {
                        ui.selectable_value(
                            &mut app.ui.scoped.wall_plate_draft.add_section,
                            Some(sec.id),
                            sec.display_name(),
                        );
                    }
                }
            });
    })
    .response
    .on_hover_text("壁の板厚と自重は断面から決まります。断面が未割当の壁版は自重が 0 になります");

    let parsed_extent: Option<[f64; 2]> = {
        let a = app.ui.scoped.wall_plate_draft.add_extent[0]
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite());
        let b = app.ui.scoped.wall_plate_draft.add_extent[1]
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite());
        a.zip(b).map(|(a, b)| [a, b])
    };
    let extent: Option<[f64; 2]> = if use_story_height {
        None
    } else {
        parsed_extent
    };
    let extent_ok = use_story_height || parsed_extent.is_some();
    let span = app.ui.scoped.wall_plate_draft.add_span;
    let span_ok = sepika_core::model::span_is_valid(span);
    let anchor: Option<RegionAnchor> = match (
        app.ui.scoped.wall_plate_draft.add_nodes[0],
        app.ui.scoped.wall_plate_draft.add_nodes[1],
    ) {
        (Some(a), Some(b)) if a != b => {
            if to_region {
                Some(RegionAnchor::FloorRegion { nodes: [a, b] })
            } else if span_ok {
                Some(RegionAnchor::Line {
                    nodes: [a, b],
                    span,
                    transfer: app.ui.scoped.wall_plate_draft.add_transfer,
                })
            } else {
                None
            }
        }
        _ => None,
    };

    if !to_region && !span_ok {
        ui.label("取付き線の区間は始端 < 終端にしてください");
    }
    let ready = anchor.is_some() && extent_ok;
    if !ready {
        ui.label("取付き先の節点（相異なる2点）と立ち上がり高さを指定してください");
    }
    if ui
        .add_enabled(ready, egui::Button::new("+ 取り付く壁版を追加"))
        .clicked()
    {
        if let Some(anchor) = anchor {
            app.core.scoped.undo.run(
                &mut app.core.model,
                Box::new(AddAttachedWallPlate {
                    anchor,
                    extent,
                    section: app.ui.scoped.wall_plate_draft.add_section,
                    opening_area: 0.0,
                    opening_weight: 0.0,
                }),
            );
            app.core.scoped.staleness.mark_edited();
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    fn plate_model() -> (sepika_core::model::Model, Vec<NodeId>) {
        use sepika_core::model::Node;
        let mut m = sepika_core::model::Model::default();
        for (i, c) in [
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
        ]
        .iter()
        .enumerate()
        {
            m.nodes.push(Node {
                id: NodeId(i as u32),
                coord: *c,
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        let ids: Vec<NodeId> = m.nodes.iter().map(|n| n.id).collect();
        (m, ids)
    }

    fn enclosed(id: u32, section: Option<SectionId>) -> WallPlate {
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(id),
            shape: WallPlateShape::Enclosed,
            section,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        }
    }

    fn add_distinct_wall(
        model: &mut sepika_core::model::Model,
        first_boundary: &[NodeId],
        id: u32,
        section: Option<SectionId>,
    ) {
        let boundary = if id == 0 {
            first_boundary.to_vec()
        } else {
            first_boundary
                .iter()
                .map(|node_id| {
                    let mut node = model.node(*node_id).unwrap().clone();
                    node.id = NodeId(model.nodes.len() as u32);
                    node.coord[0] += 5000.0 * f64::from(id);
                    let node_id = node.id;
                    model.nodes.push(node);
                    node_id
                })
                .collect()
        };
        assert_eq!(
            model.add_enclosed_wall_plate_from_nodes(&boundary, enclosed(id, section)),
            WallPlateId(id)
        );
        model.wall_regions.push(sepika_core::model::WallRegion {
            id: sepika_core::ids::WallRegionId(id),
            name: String::new(),
            boundary,
            wall_plate_ids: vec![WallPlateId(id)],
            posts: Vec::new(),
        });
        model.validate_assignment_region_identity().unwrap();
    }

    fn attrs_frame(
        ctx: &egui::Context,
        app: &mut App,
        events: Vec<egui::Event>,
    ) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1600.0, 1400.0),
                )),
                events,
                ..Default::default()
            },
            |ui| attrs_form(ui, app),
        )
    }

    fn attrs_click(ctx: &egui::Context, app: &mut App, label: &str) -> egui::FullOutput {
        attrs_frame(ctx, app, vec![]);
        let output = attrs_frame(ctx, app, vec![]);
        let pos = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                egui::epaint::Shape::Text(text) if text.galley.job.text == label => {
                    Some(text.visual_bounding_rect().center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("表示されないラベル: {label}"));
        attrs_frame(
            ctx,
            app,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        attrs_frame(
            ctx,
            app,
            vec![egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        )
    }

    fn attrs_app(individual_openings: bool) -> App {
        let (mut model, boundary) = plate_model();
        let mut plate = enclosed(0, None);
        plate.dl_support = Some(sepika_core::model::WallDlSupport::LowerBeam);
        plate.opening_area = 123456.78912345678;
        plate.opening_weight = 123.45678912345678;
        plate.loads = vec![
            AreaLoad {
                kind: "  増打ち  ".into(),
                value: 0.0012345678912345678,
            },
            AreaLoad {
                kind: "仕上げ".into(),
                value: -0.0009876543219876543,
            },
            AreaLoad {
                kind: String::new(),
                value: 0.0,
            },
        ];
        if individual_openings {
            plate.openings = vec![WallOpening {
                width: 800.1234567891234,
                height: 900.9876543219876,
                offset: Some([300.1234567891234, 500.9876543219876]),
            }];
        }
        model.add_enclosed_wall_plate_from_nodes(&boundary, plate);
        let mut app = App::default();
        app.core.model = model;
        app.ui.scoped.wall_plate_draft.target = Some(WallPlateId(0));
        app
    }

    #[test]
    fn attrs_gui_preserves_loads_and_fractional_openings_through_undo_redo_and_ovika() {
        for individual in [false, true] {
            let ctx = egui::Context::default();
            let mut app = attrs_app(individual);
            let before = app.core.model.wall_plates[0].clone();
            attrs_click(&ctx, &mut app, "下辺");
            attrs_click(&ctx, &mut app, "✔ 適用");
            let after = app.core.model.wall_plates[0].clone();
            assert!(after.slit.beam_face[0]);
            assert_eq!(after.loads, before.loads);
            assert_eq!(after.opening_area, before.opening_area);
            assert_eq!(after.opening_weight, before.opening_weight);
            assert_eq!(after.openings, before.openings);
            app.core.scoped.undo.undo(&mut app.core.model);
            assert_eq!(app.core.model.wall_plates[0], before);
            app.core.scoped.undo.redo(&mut app.core.model);
            assert_eq!(app.core.model.wall_plates[0], after);
            let path = std::env::temp_dir()
                .join(format!("sepika-wall-attrs-{}.ovika", uuid::Uuid::new_v4()));
            sepika_io::ovika::save_ovika(&path, &app.core.model, Default::default()).unwrap();
            let restored = sepika_io::ovika::load_ovika(&path).unwrap().model;
            std::fs::remove_file(path).unwrap();
            assert_eq!(restored.wall_plates[0], after);
            let mut reopened = App::default();
            reopened.core.model = restored;
            reopened.ui.scoped.wall_plate_draft.target = Some(WallPlateId(0));
            let ctx = egui::Context::default();
            attrs_click(&ctx, &mut reopened, "✔ 適用");
            assert_eq!(reopened.core.model.wall_plates[0], after);
        }
    }

    #[test]
    fn attrs_gui_edits_load_rows_independently() {
        let ctx = egui::Context::default();
        let mut app = attrs_app(false);
        let before = app.core.model.wall_plates[0].loads.clone();
        attrs_click(
            &ctx,
            &mut app,
            &to_display::area_load_kn_per_m2(before[1].value).to_string(),
        );
        attrs_frame(
            &ctx,
            &mut app,
            vec![
                egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers {
                        ctrl: true,
                        command: true,
                        ..Default::default()
                    },
                },
                egui::Event::Text("2.3456789".into()),
            ],
        );
        attrs_click(&ctx, &mut app, "✔ 適用");
        let loads = &app.core.model.wall_plates[0].loads;
        assert_eq!(loads.len(), 3);
        assert_eq!(loads[0], before[0]);
        assert_eq!(loads[1].kind, before[1].kind);
        assert_eq!(loads[1].value, to_internal::area_load_kn_per_m2(2.3456789));
        assert_eq!(loads[2], before[2]);
        attrs_click(&ctx, &mut app, "+ 面荷重を追加");
        attrs_click(&ctx, &mut app, "✔ 適用");
        assert_eq!(app.core.model.wall_plates[0].loads.len(), 4);
        attrs_click(&ctx, &mut app, "削除");
        attrs_click(&ctx, &mut app, "✔ 適用");
        assert_eq!(app.core.model.wall_plates[0].loads[0].kind, before[1].kind);
    }

    #[test]
    fn attrs_gui_rejects_nonfinite_openings_without_model_or_history_changes() {
        for invalid in ["NaN", "inf", "-inf", "1e309"] {
            for field in 0..6 {
                let ctx = egui::Context::default();
                let mut app = attrs_app(false);
                attrs_click(&ctx, &mut app, "下辺");
                attrs_click(&ctx, &mut app, "✔ 適用");
                app.core.scoped.undo.undo(&mut app.core.model);
                let before = rmp_serde::to_vec_named(&app.core.model).unwrap();
                let revision = app.core.scoped.undo.revision();
                let undo = app.core.scoped.undo.undo_label().map(str::to_owned);
                let redo = app.core.scoped.undo.redo_label().map(str::to_owned);
                let draft = &mut app.ui.scoped.wall_plate_draft;
                match field {
                    0 => draft.opening_area = invalid.into(),
                    1 => draft.opening_weight = invalid.into(),
                    2 => draft.openings = format!("{invalid}x900"),
                    3 => draft.openings = format!("800x{invalid}"),
                    4 => draft.openings = format!("800x900@{invalid},500"),
                    _ => draft.openings = format!("800x900@300,{invalid}"),
                }
                let output = attrs_click(&ctx, &mut app, "✔ 適用");
                assert!(output.shapes.iter().any(|shape| matches!(&shape.shape,
                    egui::epaint::Shape::Text(text) if text.galley.job.text.contains("有限の数値"))));
                assert_eq!(rmp_serde::to_vec_named(&app.core.model).unwrap(), before);
                assert_eq!(app.core.scoped.undo.revision(), revision);
                assert_eq!(app.core.scoped.undo.undo_label(), undo.as_deref());
                assert_eq!(app.core.scoped.undo.redo_label(), redo.as_deref());
            }
        }
    }

    #[test]
    fn section_change_preserves_selected_wall_and_active() {
        assert_section_change_preserves_selection(WallPlateId(0));
    }

    #[test]
    fn section_change_preserves_other_wall_and_active() {
        assert_section_change_preserves_selection(WallPlateId(1));
    }

    fn assert_section_change_preserves_selection(selected_plate: WallPlateId) {
        let (mut model, ids) = plate_model();
        let mut section = crate::sample::portal_frame().sections[0].clone();
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
        section.thickness = Some(180.0);
        model.sections.push(section.clone());
        section.id = SectionId(1);
        section.thickness = Some(200.0);
        model.sections.push(section);
        for id in 0..2 {
            add_distinct_wall(&mut model, &ids, id, Some(SectionId(0)));
        }
        let (_, before, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let selected = before
            .generated_elem_ids()
            .find(|id| before.plate_of(*id) == Some(selected_plate))
            .unwrap();
        let mut app = App::default();
        app.core.model = model;
        app.select_member(selected);
        let selection = crate::app::GeometrySelection::Members {
            ids: vec![selected],
            active: Some(selected),
        };

        set_wall_plate_section(&mut app, WallPlateId(0), Some(SectionId(1)));

        assert_eq!(app.core.model.wall_plates[0].section, Some(SectionId(1)));
        let (_, after, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        for id in before.generated_elem_ids() {
            assert_eq!(after.plate_of(id), before.plate_of(id));
        }
        assert_eq!(app.ui.scoped.selection, selection);
    }

    #[test]
    fn section_change_clears_generated_selection_before_ids_shift() {
        let (mut model, ids) = plate_model();
        model
            .sections
            .push(crate::sample::portal_frame().sections[0].clone());
        model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
        for id in 0..2 {
            add_distinct_wall(&mut model, &ids, id, (id == 1).then_some(SectionId(0)));
        }
        let (_, before, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let selected = before
            .generated_elem_ids()
            .find(|id| before.plate_of(*id) == Some(WallPlateId(1)))
            .unwrap();
        let mut app = App::default();
        app.core.model = model;
        app.select_member(selected);

        set_wall_plate_section(&mut app, WallPlateId(0), Some(SectionId(0)));

        let (_, after, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        assert_eq!(after.plate_of(selected), Some(WallPlateId(0)));
        assert_eq!(app.ui.scoped.selection, crate::app::GeometrySelection::None);

        app.select_member(selected);
        set_wall_plate_section(&mut app, WallPlateId(0), None);
        let (_, restored, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        assert_eq!(restored.plate_of(selected), Some(WallPlateId(1)));
        assert_eq!(app.ui.scoped.selection, crate::app::GeometrySelection::None);
    }

    #[test]
    fn rejected_section_change_preserves_generated_selection_and_active() {
        let (mut model, ids) = plate_model();
        model
            .sections
            .push(crate::sample::portal_frame().sections[0].clone());
        model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
        for id in 0..2 {
            add_distinct_wall(&mut model, &ids, id, (id == 1).then_some(SectionId(0)));
        }
        let (_, before, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let selected = before.generated_elem_ids().next().unwrap();
        let mut app = App::default();
        app.core.model = model;
        app.select_member(selected);

        for plate in [WallPlateId(0), WallPlateId(1), WallPlateId(99)] {
            set_wall_plate_section(&mut app, plate, Some(SectionId(99)));
            assert_eq!(app.ui.scoped.selection.members(), &[selected]);
            assert_eq!(app.ui.scoped.selection.active_member(), Some(selected));
        }
        assert_eq!(app.core.model.wall_plates[0].section, None);
        assert_eq!(app.core.model.wall_plates[1].section, Some(SectionId(0)));
    }

    #[test]
    fn region_unassignment_clears_selection_before_generated_id_is_reused() {
        use sepika_core::ids::WallPlateAssignmentRegionId;
        let (mut model, ids) = plate_model();
        model
            .sections
            .push(crate::sample::portal_frame().sections[0].clone());
        model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
        for id in 0..2 {
            add_distinct_wall(&mut model, &ids, id, Some(SectionId(0)));
        }
        let (_, before, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let selected = before
            .generated_elem_ids()
            .find(|id| before.plate_of(*id) == Some(WallPlateId(0)))
            .unwrap();
        let mut app = App::default();
        app.core.model = model;
        app.select_member(selected);
        run_wall_region_command(
            &mut app,
            Box::new(SetWallPlateRegionNoPlate {
                region: WallPlateAssignmentRegionId(0),
            }),
        );
        let (_, after, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        assert_eq!(after.plate_of(selected), Some(WallPlateId(0)));
        assert_eq!(app.ui.scoped.selection, crate::app::GeometrySelection::None);
    }

    #[test]
    fn inspector_section_usage_and_highlight_include_generated_wall() {
        let (mut model, ids) = plate_model();
        model
            .sections
            .push(crate::sample::portal_frame().sections[0].clone());
        model.add_enclosed_wall_plate_from_nodes(&ids, enclosed(0, Some(SectionId(0))));
        model.wall_regions.push(sepika_core::model::WallRegion {
            id: sepika_core::ids::WallRegionId(0),
            name: String::new(),
            boundary: ids,
            wall_plate_ids: vec![WallPlateId(0)],
            posts: Vec::new(),
        });
        let mut app = App::default();
        app.core.model = model;
        let display = crate::viewer::wall_expanded_view_model(&app.core.model);
        let used = crate::app::panels::inspector::section_member_ids(&display, SectionId(0));
        assert_eq!(used.len(), 1);
        let wall_id = used[0];
        assert!(app.core.model.element(wall_id).is_none());
        assert_eq!(
            display.element(wall_id).unwrap().section,
            Some(SectionId(0))
        );
        app.select_members(used, None);
        assert_eq!(app.ui.scoped.selection.members(), &[wall_id]);
    }

    /// 「解析要素」列のホバーは、要素にならない理由を実際の状態どおりに述べる。
    ///
    /// 理由の言い分けを誤ると、利用者は直しようのない案内を読むことになる。
    /// とくに「どの壁領域にも帰属していない」を「4 節点でない」と言ってしまうと、
    /// 境界の節点数を疑って時間を使わせる。
    #[test]
    fn test_not_element_reason_distinguishes_causes() {
        let (mut m, ids) = plate_model();

        m.add_enclosed_wall_plate_from_nodes(&ids, enclosed(0, Some(SectionId(0))));
        assert!(
            not_element_reason(&m.wall_plates[0], &m).contains("どの壁領域にも帰属していません")
        );

        m.wall_regions.push(sepika_core::model::WallRegion {
            id: sepika_core::ids::WallRegionId(0),
            name: String::new(),
            boundary: ids[..3].to_vec(),
            wall_plate_ids: vec![WallPlateId(0)],
            posts: Vec::new(),
        });
        assert!(not_element_reason(&m.wall_plates[0], &m).contains("4 節点ではありません"));

        m.wall_regions[0].boundary = ids.clone();
        m.wall_plates[0].section = None;
        assert!(not_element_reason(&m.wall_plates[0], &m).contains("断面が割り当たっていません"));

        let mut attached = enclosed(1, None);
        attached.shape = WallPlateShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [ids[0], ids[1]],
                span: [0.0, 1.0],
                transfer: Default::default(),
            },
            extent: Some([900.0, 900.0]),
        };
        assert!(not_element_reason(&attached, &m).contains("取り付く壁版"));
    }

    /// 空文字列は「個別開口なし」を表し、空の Vec になること。
    #[test]
    fn test_parse_openings_empty_is_empty_vec() {
        assert_eq!(parse_openings("").unwrap(), Vec::new());
        assert_eq!(parse_openings("   ").unwrap(), Vec::new());
    }

    /// 課題例の「,」区切り＋位置指定付き開口が正しくパースされること
    /// （offset のカンマと開口区切りのカンマの曖昧性を解消できているか）。
    #[test]
    fn test_parse_openings_comma_separated_with_offset() {
        let openings = parse_openings("1000x2000, 800x900@3000,500").unwrap();
        assert_eq!(
            openings,
            vec![
                WallOpening {
                    width: 1000.0,
                    height: 2000.0,
                    offset: None,
                },
                WallOpening {
                    width: 800.0,
                    height: 900.0,
                    offset: Some([3000.0, 500.0]),
                },
            ]
        );
    }

    /// 改行区切り（1行1開口）でも同じ結果になること。
    #[test]
    fn test_parse_openings_newline_separated() {
        let openings = parse_openings("1000x2000\n800x900@3000,500").unwrap();
        assert_eq!(
            openings,
            vec![
                WallOpening {
                    width: 1000.0,
                    height: 2000.0,
                    offset: None,
                },
                WallOpening {
                    width: 800.0,
                    height: 900.0,
                    offset: Some([3000.0, 500.0]),
                },
            ]
        );
    }

    /// 大文字 'X' や前後の空白を許容すること。
    #[test]
    fn test_parse_openings_tolerates_whitespace_and_uppercase_x() {
        let openings = parse_openings("  1000 X 2000  ").unwrap();
        assert_eq!(
            openings,
            vec![WallOpening {
                width: 1000.0,
                height: 2000.0,
                offset: None
            }]
        );
    }

    /// 'x' を含まない不正な書式はエラーになること。
    #[test]
    fn test_parse_openings_rejects_missing_x_separator() {
        let err = parse_openings("1000,2000").unwrap_err();
        assert!(err.contains("1000"), "err={err}");
    }

    /// 数値でない幅・高さはエラーになること。
    #[test]
    fn test_parse_openings_rejects_non_numeric() {
        assert!(parse_openings("abcxdef").is_err());
    }

    /// 幅・高さが 0 以下はエラーになること。
    #[test]
    fn test_parse_openings_rejects_non_positive_dims() {
        assert!(parse_openings("0x2000").is_err());
        assert!(parse_openings("1000x-5").is_err());
    }

    /// 位置指定の書式が 'x,z' でない場合はエラーになること。
    #[test]
    fn test_parse_openings_rejects_malformed_offset() {
        assert!(parse_openings("1000x2000@3000").is_err());
    }

    /// format_openings は parse_openings の逆変換になっていること（往復一致）。
    #[test]
    fn test_format_openings_roundtrip() {
        let openings = vec![
            WallOpening {
                width: 1000.0,
                height: 2000.0,
                offset: None,
            },
            WallOpening {
                width: 800.0,
                height: 900.0,
                offset: Some([3000.0, 500.0]),
            },
        ];
        let formatted = format_openings(&openings);
        assert_eq!(parse_openings(&formatted).unwrap(), openings);
    }

    /// 空リストは空文字列へ整形されること。
    #[test]
    fn test_format_openings_empty() {
        assert_eq!(format_openings(&[]), "");
    }
}
