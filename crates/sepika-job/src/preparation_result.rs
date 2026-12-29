//! 準備計算済みのモデルと解析条件から、確認・保存用の計算結果を集計する。

use crate::AnalysisSettings;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{LoadCaseKind, Model, StoryLevelKind, StoryStructure, ZoneSource};
use sepika_design_jp::secondary::width_thickness::{s_member_rank_by_kihon, steel_member_use_of};
use sepika_element::springs::panel_gen::GeneratedPanel;
use sepika_solver::statics::analysis::{AiMode, SeismicDir};
use std::time::SystemTime;

/// 準備計算の結果（解析前の確認用）。GUI 非依存。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PreparationResult {
    /// 実行時刻。
    pub computed_at: SystemTime,
    /// 建物全体の諸元。
    pub summary: PrepSummary,
    /// 階の分布（下階→上階。`model.stories` と同順）。
    pub stories: Vec<PrepStoryRow>,
    /// 地震力（Ai 分布）の算定結果。算定できなかった場合は `None`。
    pub seismic: Option<PrepSeismic>,
    /// 地震力を算定できなかった理由（`seismic` が `None` のとき）。
    pub seismic_note: Option<String>,
    /// 剛域・危険断面位置の算定結果（剛域長 λ または柱フェース距離が
    /// 付いた部材のみ。部材 ID 昇順）。
    pub rigid_zones: Vec<PrepRigidZoneRow>,
    /// 算定対象となった梁要素の総数（`rigid_zones` はそのうち λ・フェース距離の
    /// いずれかが 0 でないもの）。
    pub rigid_zone_candidates: usize,
    /// 断面性能（`model.sections` と同順）。
    pub sections: Vec<PrepSectionRow>,
    /// 鋼断面の幅厚比・部材ランク（断面 × 部材用途 × 材料でまとめる）。
    pub width_thickness: Vec<PrepWidthThicknessRow>,
    pub rc_column_shapes: Vec<PrepColumnShapeRow>,
    pub rc_column_rank_method: sepika_core::model::RcColumnRankMethod,
    pub rc_wing_shear_method: sepika_core::model::RcWingShearMethod,
    /// RC柱・梁と剛性を割り増した部材の解析用断面性能。
    pub member_stiffness: Vec<PrepMemberStiffnessRow>,
    /// 剛性割増しの算定対象となった梁要素の総数。
    pub member_stiffness_candidates: usize,
    #[serde(default)]
    pub rc_frame_stiffness: sepika_core::model::RcFrameStiffness,
    /// 耐震壁の面内有効せん断断面積の算定方式と、壁要素ごとの開口低減後の値。
    #[serde(default)]
    pub wall_shear_area_method: sepika_core::model::WallShearAreaMethod,
    #[serde(default)]
    pub wall_shear_areas_mm2: Vec<(ElemId, f64)>,
    /// ねじり解放（i 端ねじれピン）の対象外となり、ねじり剛性が残る部材。
    /// 部材 ID 昇順。設定が OFF（全部材で保持）のときは空。
    pub torsion_skipped: Vec<PrepTorsionSkipRow>,
    /// ねじり解放の設定が有効か（`Model::girder_torsion == ReleaseIEnd`）。
    /// false のときは全部材でねじり剛性を保持している。
    pub torsion_release_enabled: bool,
    /// 生成した仕口パネル（節点 index の昇順）。設定が OFF のときは空。
    #[serde(default)]
    pub panels: Vec<PrepPanelRow>,
    /// 仕口パネルのモデル化が有効か（`Model::panel_zone` が有効）。
    /// false のときは接合部を剛節点として扱っている。
    #[serde(default)]
    pub panel_modeling_enabled: bool,
    /// 荷重ケースの集計（`model.load_cases` と同順）。
    pub load_cases: Vec<PrepLoadCaseRow>,
    /// 矩形RC大梁の梁本体・床板実重複控除 `[N]`。仕上げ・付加重量・嵩上げは含まない。
    pub girder_self_weights: Vec<sepika_load::self_weight::GirderSelfWeightBreakdown>,
    #[serde(default)]
    pub slab_loads: Vec<PrepSlabLoad>,
    /// 床板ID・採用材料・左右・作用区間別の嵩上げ設計重量と物理質量。
    pub beam_upstands: Vec<sepika_load::self_weight::BeamUpstandSegment>,
    /// モデル整合性チェックのエラー件数。
    pub diag_errors: usize,
    /// モデル整合性チェックの警告件数。
    pub diag_warnings: usize,
    #[serde(default)]
    pub notices: Vec<sepika_core::diagnostic::Diagnostic>,
    /// 未設定の床板割当領域（計算前に確認し、結果・帳票へ常時記載する）。
    #[serde(default)]
    pub unset_floor_regions: Vec<sepika_core::ids::FloorPlateAssignmentRegionId>,
    /// 未設定の壁版割当領域（計算前に確認し、結果・帳票へ常時記載する）。
    #[serde(default)]
    pub unset_wall_regions: Vec<sepika_core::ids::WallPlateAssignmentRegionId>,
    #[serde(default)]
    pub analysis_contract_version: u32,
}

impl PreparationResult {
    /// 局所 y・z の2行を1部材として数える。
    pub fn rigid_zone_member_count(&self) -> usize {
        self.rigid_zones.len() / 2
    }

    /// 基部せん断力 Q1 / 地震用重量の総和。地震力が未算定または総和が正でなければ未算定。
    pub fn base_shear_coefficient(&self) -> Option<f64> {
        let weight_n = self.summary.total_seismic_weight;
        let seismic = self.seismic.as_ref()?;
        (weight_n > 0.0).then_some(seismic.base_shear / weight_n)
    }

    /// 大梁ごとの躯体・スラブ重複・立上り・重複控除後の合計 [N]。
    pub fn girder_weights_n(
        &self,
        w: &sepika_load::self_weight::GirderSelfWeightBreakdown,
    ) -> [f64; 4] {
        let upstand: f64 = self
            .beam_upstands
            .iter()
            .filter(|s| s.beam == sepika_core::model::SupportMemberId::Primary(w.element))
            .map(|s| s.design_weight_n)
            .sum();
        [
            w.body_weight_n,
            w.slab_overlap_weight_n,
            upstand,
            w.body_weight_n - w.slab_overlap_weight_n + upstand,
        ]
    }

    pub fn is_current_contract(&self) -> bool {
        self.analysis_contract_version == sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION
    }

    /// 解析を進めてよい状態か（整合性チェックにエラーがないか）。
    ///
    /// 必要な床板割当が未設定なら準備結果を生成しない。残る未設定は警告として扱う。
    pub fn is_ready(&self) -> bool {
        self.diag_errors == 0
    }

    /// 未設定の割当領域が残っているか。
    pub fn has_unset_regions(&self) -> bool {
        !self.unset_floor_regions.is_empty() || !self.unset_wall_regions.is_empty()
    }
}

/// 建物全体の諸元。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepSummary {
    pub n_nodes: usize,
    pub n_elements: usize,
    pub n_stories: usize,
    /// 支点（拘束を持つ節点）の数。階の自動生成が作る剛床代表節点は
    /// 面外拘束を持つが実際の支点ではないため除外する。
    pub n_supports: usize,
    /// 剛床（ダイアフラム）の総数。
    pub n_diaphragms: usize,
    /// 地盤面（GL）標高 `[mm]`。
    pub ground_elevation: f64,
    /// 建築物の高さ h `[mm]`（GL から PH 階を除く最上階の床レベルまで）。
    pub height_mm: f64,
    /// 略算周期の鉄骨造高さ比 α。
    pub steel_height_ratio: f64,
    /// 地震用重量の総和 ΣW `[N]`。
    pub total_seismic_weight: f64,
    /// 質量モデルの方式。
    pub mass_method: sepika_core::model::MassMethod,
}

/// 階の分布 1 行。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepStoryRow {
    pub wall_weights: Vec<sepika_core::model::WallStoryWeight>,
    pub name: String,
    /// 床レベル `[mm]`（モデル座標）。
    pub elevation: f64,
    /// 階高 `[mm]`（直下階との差。最下階は GL からの高さ）。
    pub height: f64,
    /// その階に属する節点数。
    pub n_nodes: usize,
    /// その階の剛床（ダイアフラム）数。
    pub n_diaphragms: usize,
    /// 地震用重量 Wi `[N]`（未設定は 0）。
    pub weight: f64,
    /// 自動算定重量 `[N]`。未算定・陳腐化は `None`。
    #[serde(default)]
    pub calculated_weight: Option<f64>,
    /// 当該階以上の累積地震用重量 ΣWj `[N]`。
    pub cumulative_weight: f64,
    pub structure: StoryStructure,
    pub level_kind: StoryLevelKind,
}

/// 床板ごとの準備計算時の面荷重 [N/mm²]。版の自重が未解決、または用途が未設定なら該当欄は None。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepSlabLoad {
    pub slab: sepika_core::ids::SlabId,
    pub self_weight_n_per_mm2: Option<f64>,
    pub finish_n_per_mm2: f64,
    /// 床・小梁・架構・地震用の順。
    pub live_n_per_mm2: Option<[f64; 4]>,
}

/// 地震力（Ai 分布）の算定諸元と層ごとの結果。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepSeismic {
    /// 設計用一次固有周期 T `[s]`。
    pub t: f64,
    /// T の算定法（略算／精算）。
    pub t_mode: AiMode,
    /// 地盤種別に応じた Tc `[s]`。
    pub tc: f64,
    /// 振動特性係数 Rt。
    pub rt: f64,
    pub z: f64,
    pub c0: f64,
    pub soil: sepika_load::ai::SoilClass,
    /// 層ごとの結果（`stories` と同順＝下階→上階）。
    pub rows: Vec<PrepSeismicRow>,
    /// 基部せん断力 Q1 `[N]`（最下層の Qi）。
    pub base_shear: f64,
    /// Pi の算定で負値が現れ 0 へクランプしたか（重量分布の異常シグナル）。
    pub clamped_negative_pi: bool,
}

/// 地震力（Ai 分布）の 1 層分。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepSeismicRow {
    pub name: String,
    /// 当該階の地震用重量 Wi `[N]`。
    pub weight: f64,
    /// 当該階以上の累積地震用重量 ΣWj `[N]`。
    pub cumulative_weight: f64,
    /// 重量比 αi。
    pub alpha: f64,
    /// 高さ方向分布係数 Ai。
    pub ai: f64,
    /// 層せん断力係数 Ci（PH 階は震度 k、地下階は水平震度 K）。
    pub ci: f64,
    /// 層せん断力 Qi `[N]`。
    pub qi: f64,
    /// 層の水平外力 Pi `[N]`。
    pub pi: f64,
    pub level_kind: StoryLevelKind,
}

/// ねじり解放（i 端ねじれピン）の対象外となった部材の 1 行。
///
/// 対象外になるのは「解放すると材軸まわりの回転を拘束するものがない節点が
/// 生じる部材」で、この部材だけがねじり剛性 GJ/L を保持する。ねじり剛性を
/// もともと持たない部材（断面の J≤0・材料の G≤0・トラス扱いのブレース）は
/// 解放してもしなくても剛性が 0 のため、この表には含めない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepTorsionSkipRow {
    pub elem: ElemId,
    /// 部材種別（柱／梁／ブレース）。
    pub kind: sepika_design_jp::MemberKind,
    /// 判定に落ちた節点（この節点の材軸まわり回転を拘束するものがない）。
    pub node: NodeId,
}

/// 生成した仕口パネル 1 箇所分。
///
/// S 造の柱梁接合節点に設けたパネルの寸法とせん断剛性を示す。
/// `Model::panel_zone` が無効なとき、および RC 接合部では空になる。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepPanelRow {
    /// 接合部の節点。
    pub node: NodeId,
    /// 方向別パネル寸法 dc `[mm]`。要素順は柱の強軸・弱軸。
    pub dc: [f64; 2],
    /// 梁フランジ板厚中心間距離 db `[mm]`。要素順は柱の強軸・弱軸。
    pub db: [f64; 2],
    /// せん断抵抗板1枚あたりの有効厚 tp `[mm]`。要素順は柱の強軸・弱軸。
    pub tp: [f64; 2],
    /// 実効体積 Ve `[mm³]`。要素順は柱の強軸・弱軸。
    pub ve: [f64; 2],
    /// パネルの初期せん断剛性 [N·mm/rad]。要素順は柱の強軸・弱軸。
    pub k_panel: [f64; 2],
}

/// 剛域の算定結果 1 部材分。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepRigidZoneRow {
    /// 剛域を評価した局所変位方向。
    pub direction: char,
    pub elem: ElemId,
    /// 部材種別（柱／梁／ブレース。断面用途に基づく設計上の分類）。
    pub kind: sepika_design_jp::MemberKind,
    pub node_i: NodeId,
    pub node_j: NodeId,
    /// 材長 L `[mm]`（節点間距離）。
    pub length: f64,
    /// i 端・j 端の剛域長 λ `[mm]`。
    pub zone_i: f64,
    pub zone_j: f64,
    pub source_i: ZoneSource,
    pub source_j: ZoneSource,
    /// i 端・j 端の柱フェース距離 `[mm]`（危険断面位置の基準）。
    pub face_i: f64,
    pub face_j: f64,
    /// i 端・j 端の仕口パネル分オフセット `[mm]`（パネルがない端は 0）。
    /// 剛域長とは別の量で、剛体アーム長は両者の大きい方になる。
    pub panel_offset_i: f64,
    pub panel_offset_j: f64,
    /// 可とう長 L' = L − 剛体アーム長 `[mm]`（剛域長とパネルオフセットの大きい方を控除）。
    pub clear_length: f64,
    /// 剛域比（剛体アーム長の合計）/ L。
    pub ratio: f64,
}

/// 断面性能 1 行（弾性解析に用いる断面諸量）。
///
/// J は算定元に従って解決し、未算定は理由とともに保持する。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepSectionRow {
    pub section: SectionId,
    /// 断面符号。階と組で断面の同一性キーになるため、単独では一意にならない。
    pub name: String,
    /// 階（階を持たない断面は `None`）。同じ符号の断面を見分けるために併記する。
    pub floor: Option<String>,
    /// 形状種別の表示名（形状定義を持たない断面は `None`）。
    pub shape_label: Option<String>,
    /// この断面を割り当てられた部材の数。
    pub n_elements: usize,
    /// 断面積 A `[mm²]`。
    pub area: Option<f64>,
    /// 断面二次モーメント Iy・Iz `[mm⁴]`（y=強軸まわり）。
    pub iy: Option<f64>,
    pub iz: Option<f64>,
    /// ねじり定数 J `[mm⁴]`。未算定は `None`。
    pub j: Option<f64>,
    /// せん断有効断面積 Asy・Asz `[mm²]`。
    pub as_y: f64,
    pub as_z: f64,
    /// せい D・幅 B `[mm]`。
    pub depth: f64,
    pub width: f64,
    /// 断面二次半径 iy・iz `[mm]`（√(I/A)。座屈長さ比の確認用）。
    pub ry: Option<f64>,
    pub rz: Option<f64>,
    pub unavailable_reason: Option<String>,
    /// この断面に割り当てられた材料名（複数あれば「〜 他N」）。未割当は `None`。
    pub material: Option<String>,
    /// 代表材料のヤング係数 E [N/mm²]。
    pub young: Option<f64>,
}

/// 鋼断面の幅厚比・部材ランク 1 行。
///
/// ランクは断面形状・部材用途（柱／梁）・鋼種でのみ決まるため、同じ組合せの
/// 部材は 1 行にまとめる（大規模モデルで行数が部材数に比例して増えるのを避ける）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepWidthThicknessRow {
    pub section: SectionId,
    pub section_name: String,
    /// 幅厚比表の行（柱／梁）。
    pub member_use: sepika_design_jp::secondary::width_thickness::SteelMemberUse,
    pub material: String,
    /// この組合せに該当する部材の数。
    pub n_elements: usize,
    /// 幅厚比の最大値または径厚比。算定できない形状は `None`。
    pub max_ratio: Option<f64>,
    /// 幅厚比による部材ランク（FA〜FD）。判定できない形状は `None`。
    pub rank: Option<sepika_design_jp::secondary::holding_capacity::MemberRank>,
    /// 部材種別を算定できない理由。
    pub reason: Option<String>,
}

/// 部材の剛性割増しを示す行。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepMemberStiffnessRow {
    pub elem: ElemId,
    /// 部材種別（柱／梁／ブレース）。
    pub kind: sepika_design_jp::MemberKind,
    pub section_name: String,
    pub material: String,
    /// スラブ協力幅（RC 矩形梁）による強軸曲げ剛性の増大率。
    pub slab_factor: f64,
    /// 壁エレメントモデルの上下大梁の軸剛性倍率。
    #[serde(alias = "wall_girder_factor")]
    pub wall_girder_axial_factor: f64,
    #[serde(default)]
    pub wall_composite: bool,
    #[serde(default)]
    pub uses_weak_axis: bool,
    /// 元断面の A・曲げ用 I [mm²・mm⁴]。
    pub section_area: f64,
    #[serde(alias = "section_iy")]
    pub section_inertia: f64,
    /// 解析に使用する曲げ剛性用 I `[mm⁴]`。
    #[serde(alias = "effective_iy")]
    pub effective_inertia: Option<f64>,
    /// 同じく軸剛性用の断面積 `[mm²]`。
    pub effective_area: Option<f64>,
    /// 局所 y・z の変位に対応する曲げ用 I [mm⁴]、せん断有効断面積 [mm²]。
    #[serde(default)]
    pub flexural_inertia_mm4: Option<[f64; 2]>,
    #[serde(default)]
    pub shear_areas_mm2: Option<[f64; 2]>,
}

impl PrepMemberStiffnessRow {
    /// 表示軸の実効断面二次モーメントの倍率。基準値が正でなければ未算定。
    pub fn inertia_ratio(&self) -> Option<f64> {
        self.effective_inertia
            .filter(|_| self.section_inertia > 0.0)
            .map(|effective_mm4| effective_mm4 / self.section_inertia)
    }

    pub fn inertia_label(&self) -> &'static str {
        if self.uses_weak_axis {
            "Iz"
        } else {
            "Iy"
        }
    }
}

/// RC柱1断面・局所1方向の形状条件。増分解析の応答を含まない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepColumnShapeRow {
    pub elem: ElemId,
    pub position: String,
    pub axis: usize,
    pub shape: Result<sepika_design_jp::secondary::rc_column_shape::ColumnRankShape, String>,
}

fn build_column_shapes(model: &Model) -> Vec<PrepColumnShapeRow> {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::secondary::rc_column_shape::{rank_positions, ColumnRankWalls};
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
    let walls = ColumnRankWalls::new(model);
    let mut rows = Vec::new();
    for member in &model.elements {
        if !matches!(
            model.element_section(member).and_then(|s| s.shape.as_ref()),
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        ) || sepika_design_jp::MemberKind::of_element(member, model)
            != sepika_design_jp::MemberKind::Column
        {
            continue;
        }
        for &(position, label) in rank_positions(model, member) {
            let elem = model.member_at_position(member, position);
            for axis in 0..2 {
                rows.push(PrepColumnShapeRow {
                    elem: member.id,
                    position: label.trim().into(),
                    axis,
                    shape: walls.evaluate(model, &elem, &adjacency, axis),
                });
            }
        }
    }
    rows
}

/// 荷重ケースの集計 1 行。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PrepLoadCaseRow {
    pub name: String,
    pub kind: LoadCaseKind,
    pub n_nodal: usize,
    pub n_member: usize,
    /// 節点荷重・部材荷重を合わせた全体座標系の合力 `[N]`。
    /// 部材荷重の合力は集中荷重 p、分布荷重は (w1+w2)/2·(b−a) を作用方向へ投影して
    /// 積算する（等価節点力に置換する前の外力の総和であり、支点反力と釣り合う）。
    pub sum_force: [f64; 3],
}

/// 同期済みモデルを集計する。周期 [s] を取得できない場合も地震力以外の結果を返す。
pub fn build_preparation_result(
    model: &Model,
    settings: &AnalysisSettings,
    panels: &[GeneratedPanel],
    period_s: Result<f64, String>,
    (diag_errors, diag_warnings): (usize, usize),
) -> Result<PreparationResult, String> {
    let (unset_floor_regions, unset_wall_regions) = model.unset_plate_assignment_regions();
    let (seismic, seismic_note) = match build_prep_seismic(model, settings, period_s) {
        Ok(seismic) => (Some(seismic), None),
        Err(reason) => (None, Some(reason)),
    };
    let (rigid_zones, rigid_zone_candidates) = build_prep_rigid_zones(model);
    let expanded = sepika_core::wall_expand::with_wall_elements(model);
    let (member_stiffness, member_stiffness_candidates) = build_prep_member_stiffness(&expanded)?;
    let mut wall_shear_areas_mm2 = Vec::new();
    for wall in &expanded.elements {
        if wall.kind == sepika_core::model::ElementKind::Wall
            && sepika_core::model::wall_is_seismic(wall, &expanded)
        {
            let [area_mm2, _] =
                sepika_element::wall::shear_section::wall_shear_areas_mm2(wall, &expanded, true)
                    .map_err(|reason| {
                        format!(
                            "耐震壁 ID {} の面内有効せん断断面積を算定できません。{reason}",
                            wall.id.0
                        )
                    })?;
            wall_shear_areas_mm2.push((wall.id, area_mm2));
        }
    }
    let torsion_skipped = build_prep_torsion_skipped(model);
    use sepika_core::model::LoadPurpose;
    Ok(PreparationResult {
        slab_loads: model
            .slabs
            .iter()
            .map(|s| PrepSlabLoad {
                slab: s.id,
                self_weight_n_per_mm2: model.slab_self_weight_intensity(s),
                finish_n_per_mm2: s.plate.finish_intensity(),
                live_n_per_mm2: s.plate.usage.map(|u| {
                    [
                        LoadPurpose::Floor,
                        LoadPurpose::Beam,
                        LoadPurpose::Frame,
                        LoadPurpose::Seismic,
                    ]
                    .map(|purpose| u.live_load(purpose))
                }),
            })
            .collect(),
        beam_upstands: sepika_load::self_weight::all_beam_upstand_segments(model)?,
        girder_self_weights: model
            .elements
            .iter()
            .filter(|e| !model.uses_damper_total_weight(e))
            .filter_map(|e| {
                sepika_load::self_weight::girder_self_weight_breakdown(model, e).transpose()
            })
            .collect::<Result<Vec<_>, _>>()?,
        analysis_contract_version: sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION,
        computed_at: SystemTime::now(),
        summary: build_prep_summary(model),
        stories: build_prep_stories(model),
        seismic,
        seismic_note,
        rigid_zones,
        rigid_zone_candidates,
        sections: build_prep_sections(model),
        width_thickness: build_prep_width_thickness(model),
        rc_column_shapes: build_column_shapes(&expanded),
        rc_column_rank_method: model.stress_cfg.rc_column_rank_method,
        rc_wing_shear_method: model.stress_cfg.rc_wing_shear_method,
        member_stiffness,
        member_stiffness_candidates,
        rc_frame_stiffness: model.stress_cfg.rc_frame_stiffness,
        wall_shear_area_method: model.stress_cfg.wall_shear_area_method,
        wall_shear_areas_mm2,
        torsion_skipped,
        torsion_release_enabled: model.girder_torsion
            == sepika_core::model::GirderTorsionMode::ReleaseIEnd,
        panels: panels
            .iter()
            .map(|p| PrepPanelRow {
                node: p.node,
                dc: p.dc,
                db: p.db,
                tp: p.tp,
                ve: p.ve,
                k_panel: p.k_panel,
            })
            .collect(),
        panel_modeling_enabled: model.panels_enabled(),
        load_cases: build_prep_load_cases(model),
        diag_errors,
        diag_warnings,
        notices: Vec::new(),
        unset_floor_regions,
        unset_wall_regions,
    })
}

fn build_prep_summary(model: &Model) -> PrepSummary {
    PrepSummary {
        n_nodes: model.nodes.len(),
        n_elements: model.elements.len(),
        n_stories: model.layer_count(),
        n_supports: {
            let generated: std::collections::HashSet<NodeId> =
                model.generated_masters.iter().copied().collect();
            model
                .nodes
                .iter()
                .filter(|n| n.restraint.0 != 0 && !generated.contains(&n.id))
                .count()
        },
        n_diaphragms: model
            .stories
            .iter()
            .map(|s| model.diaphragms_of(s.id).count())
            .sum(),
        ground_elevation: sepika_solver::statics::analysis::ground_elevation(model),
        height_mm: sepika_solver::statics::analysis::building_height_mm(model),
        steel_height_ratio: sepika_solver::statics::analysis::steel_height_ratio(model),
        total_seismic_weight: model.layers().iter().map(|l| l.weight.unwrap_or(0.0)).sum(),
        mass_method: model.mass_method,
    }
}

pub(crate) fn calculated_weight_n(model: &Model, top: sepika_core::ids::StoryId) -> Option<f64> {
    model
        .seismic_weight_generation
        .as_ref()?
        .calculated_weights
        .iter()
        .find(|(id, _)| *id == top)
        .map(|(_, n)| *n)
}

/// 層（法規上の「i 階」）ごとの分布表。名前は下端の階、重量・所属節点・剛床・
/// 階種別は上端の階から採る（`sepika_core::model::Layer`）。
fn build_prep_stories(model: &Model) -> Vec<PrepStoryRow> {
    let layers = model.layers();
    let weights: Vec<f64> = layers.iter().map(|l| l.weight.unwrap_or(0.0)).collect();
    layers
        .iter()
        .map(|l| PrepStoryRow {
            wall_weights: model
                .stories
                .get(l.top.index())
                .map(|s| s.wall_weights.clone())
                .unwrap_or_default(),
            name: l.name.clone(),
            elevation: l.top_elevation,
            height: l.height,
            n_nodes: l.node_ids.len(),
            n_diaphragms: model.diaphragms_of(l.top).count(),
            weight: weights[l.index],
            calculated_weight: calculated_weight_n(model, l.top),
            cumulative_weight: weights[l.index..].iter().sum(),
            structure: l.structure,
            level_kind: l.level_kind,
        })
        .collect()
}

fn build_prep_seismic(
    model: &Model,
    settings: &AnalysisSettings,
    period_s: Result<f64, String>,
) -> Result<PrepSeismic, String> {
    if model.stories.is_empty() {
        return Err("階(Story)が未定義のため地震力(Ai分布)を算定できません。準備計算で階を生成してください。".into());
    }
    if !crate::weight_preparation::weights_are_current(model, settings.mass_method) {
        return Err(
            "地震用重量が現在入力と一致しません。重量の再生成原因を確認してください。".into(),
        );
    }
    sepika_solver::statics::analysis::validate_standard_seismic_diaphragms(model)
        .map_err(|err| err.to_string())?;
    let t = period_s?;
    let cfg = settings.seismic_cfg(SeismicDir::X);
    let distribution =
        sepika_solver::statics::analysis::seismic_distribution_and_layers(model, cfg, t)
            .map_err(|err| format!("地震力(Ai分布)の算定エラー: {err}"))?;
    Ok(seismic_table(settings, t, distribution))
}

pub(crate) fn seismic_table(
    settings: &AnalysisSettings,
    t: f64,
    distribution: sepika_solver::statics::analysis::SeismicDistribution,
) -> PrepSeismic {
    let cfg = settings.seismic_cfg(SeismicDir::X);
    let sepika_solver::statics::analysis::SeismicDistribution {
        distribution: dist,
        layers,
        tc,
        rt,
    } = distribution;
    let weights: Vec<f64> = layers.iter().map(|l| l.weight.unwrap_or(0.0)).collect();
    let rows: Vec<PrepSeismicRow> = layers
        .iter()
        .map(|l| {
            let i = l.index;
            PrepSeismicRow {
                name: l.name.clone(),
                weight: weights[i],
                cumulative_weight: weights[i..].iter().sum(),
                alpha: dist.alpha[i],
                ai: dist.ai[i],
                ci: dist.ci[i],
                qi: dist.qi[i],
                pi: dist.pi[i],
                level_kind: l.level_kind,
            }
        })
        .collect();
    PrepSeismic {
        t,
        t_mode: settings.ai_mode,
        tc,
        rt,
        z: cfg.z,
        c0: cfg.c0,
        soil: cfg.soil,
        base_shear: dist.qi.first().copied().unwrap_or(0.0),
        clamped_negative_pi: dist.clamped_negative_pi,
        rows,
    }
}

/// 剛域長 λ または柱フェース距離を持つ梁要素を一覧化する。
/// 返り値は `(該当部材の行, 梁要素の総数)`。
///
/// λ とフェース距離は別概念であり、S 造の仕口では
/// λ = 0 でもフェース距離は付く。危険断面位置の確認のため、
/// λ = 0 でもフェース距離を持つ部材は一覧に含める。
fn build_prep_rigid_zones(model: &Model) -> (Vec<PrepRigidZoneRow>, usize) {
    let mut candidates = 0usize;
    let mut rows = Vec::new();
    for e in &model.elements {
        if !matches!(e.kind, sepika_core::model::ElementKind::Beam) || e.nodes.len() < 2 {
            continue;
        }
        if e.section
            .and_then(|sid| model.sections.get(sid.index()))
            .is_none()
        {
            continue;
        }
        candidates += 1;
        let rz = e.rigid_zone;
        if rz.length_i <= 0.0
            && rz.length_j <= 0.0
            && rz.local_z_lengths_mm().iter().all(|&length| length <= 0.)
            && !rz
                .sources()
                .iter()
                .any(|p| p.contains(&ZoneSource::RequiresManual))
            && rz.panel_offset_i <= 0.
            && rz.panel_offset_j <= 0.
            && rz.face_i_or_zero() <= 0.0
            && rz.face_j_or_zero() <= 0.0
        {
            continue;
        }
        let (Some(ni), Some(nj)) = (
            model.nodes.get(e.nodes[0].index()),
            model.nodes.get(e.nodes[1].index()),
        ) else {
            continue;
        };
        let length = sepika_core::geom::vec3::dist(nj.coord, ni.coord);
        let adopted = model.analysis_rigid_zone(e);
        for ((direction, [zone_i, zone_j]), [arm_i, arm_j]) in [
            ('y', [rz.length_i, rz.length_j]),
            ('z', rz.local_z_lengths_mm()),
        ]
        .into_iter()
        .zip(adopted.bending_arms_mm())
        {
            let clear_length = length - arm_i - arm_j;
            rows.push(PrepRigidZoneRow {
                direction,
                elem: e.id,
                kind: sepika_design_jp::MemberKind::of_element(e, model),
                node_i: e.nodes[0],
                node_j: e.nodes[1],
                length,
                zone_i,
                zone_j,
                source_i: rz.sources()[usize::from(direction == 'z')][0],
                source_j: rz.sources()[usize::from(direction == 'z')][1],
                face_i: rz.face_i_or_zero(),
                face_j: rz.face_j_or_zero(),
                panel_offset_i: rz.panel_offset_i,
                panel_offset_j: rz.panel_offset_j,
                clear_length,
                ratio: if length > 0.0 {
                    (arm_i + arm_j) / length
                } else {
                    0.0
                },
            });
        }
    }
    (rows, candidates)
}

/// ねじり解放（i 端ねじれピン）の対象外となった部材を一覧化する。
///
/// 「ねじり剛性が残っている部材」を確認するための表なので、判定で除外された
/// 部材（[`sepika_element::frame::beam::TorsionReleaseSkip::UnrestrainedRotation`]）
/// だけを載せる。ねじり剛性をもともと持たない部材は、解放してもしなくても
/// 剛性が 0 で設計上の影響がないため対象外とする。
fn build_prep_torsion_skipped(model: &Model) -> Vec<PrepTorsionSkipRow> {
    use sepika_element::frame::beam::TorsionReleaseSkip;
    let mut rows = Vec::new();
    for e in &model.elements {
        if model.elastic_member(e.id).rotations[0][0].is_some() {
            continue;
        }
        let Some(TorsionReleaseSkip::UnrestrainedRotation { node }) =
            sepika_element::frame::beam::i_end_torsion_release_skip(e, model)
        else {
            continue;
        };
        let Ok(beam) = sepika_element::frame::beam::BeamElement::try_new(e, model) else {
            continue;
        };
        let gj = beam.g * beam.j;
        if !gj.is_finite() || gj <= 0.0 {
            continue;
        }
        rows.push(PrepTorsionSkipRow {
            elem: e.id,
            kind: sepika_design_jp::MemberKind::of_element(e, model),
            node,
        });
    }
    rows
}

fn used_sections(
    model: &Model,
    elem: &sepika_core::model::ElementData,
) -> impl Iterator<Item = SectionId> {
    let [i, j] = model.member_end_sections(elem.id);
    [
        elem.section,
        i.filter(|_| i != elem.section),
        j.filter(|_| j != elem.section && j != i),
    ]
    .into_iter()
    .flatten()
}

/// 断面性能を一覧化する。断面ごとに使用部材数と、断面が持つ主材料を添える。
fn build_prep_sections(model: &Model) -> Vec<PrepSectionRow> {
    let mut usage: Vec<usize> = vec![0; model.sections.len()];
    let mut count = |sid: Option<sepika_core::ids::SectionId>| {
        if let Some(slot) = sid.and_then(|s| usage.get_mut(s.index())) {
            *slot += 1;
        }
    };
    for e in &model.elements {
        for sid in used_sections(model, e) {
            count(Some(sid));
        }
    }
    for s in &model.slabs {
        count(s.section());
    }

    model
        .sections
        .iter()
        .enumerate()
        .map(|(i, sec)| {
            let n_elements = usage.get(i).copied().unwrap_or(0);
            let first_mat = sec
                .material
                .and_then(|mid| model.materials.get(mid.index()));
            let material = first_mat.map(|m| m.name.clone());
            let resolved = |value, basis| {
                (basis != sepika_core::model::PropertyBasis::PendingShape).then_some(value)
            };
            let area = resolved(sec.area, sec.property_basis.area);
            let iy = resolved(sec.iy, sec.property_basis.iy);
            let iz = resolved(sec.iz, sec.property_basis.iz);
            let radius = |inertia: Option<f64>| {
                area.zip(inertia).map(|(area, inertia)| {
                    if area > 0.0 && inertia > 0.0 {
                        (inertia / area).sqrt()
                    } else {
                        0.0
                    }
                })
            };
            PrepSectionRow {
                section: sec.id,
                name: sec.name.clone(),
                floor: sec.floor.clone(),
                shape_label: sec
                    .shape
                    .as_ref()
                    .map(|sh| section_shape_label(sh).to_string()),
                n_elements,
                area,
                iy,
                iz,
                j: sec.resolved_j().ok(),
                as_y: sec.as_y,
                as_z: sec.as_z,
                depth: sec.depth,
                width: sec.width,
                ry: radius(iy),
                rz: radius(iz),
                unavailable_reason: sec.ensure_properties_resolved().err(),
                material,
                young: first_mat.map(|m| m.young),
            }
        })
        .collect()
}

fn build_prep_width_thickness(model: &Model) -> Vec<PrepWidthThicknessRow> {
    use sepika_design_jp::secondary::width_thickness::{max_width_thickness, SteelMemberUse};
    let mut rows: Vec<PrepWidthThicknessRow> = Vec::new();
    let mut index: std::collections::HashMap<(SectionId, SteelMemberUse, MaterialId), usize> =
        std::collections::HashMap::new();

    for (e, sid) in model
        .elements
        .iter()
        .flat_map(|e| used_sections(model, e).map(move |sid| (e, sid)))
    {
        let Some(sec) = model.section(sid) else {
            continue;
        };
        let Some(mid) = sec.material else {
            continue;
        };
        let Some(mat) = model.materials.get(mid.index()) else {
            continue;
        };
        if !sepika_core::structure_kind::member_structure_kind(model, e).is_steel_like() {
            continue;
        }
        let Some(shape) = sec.shape.as_ref() else {
            continue;
        };
        let Some(member_use) = steel_member_use_of(e, model) else {
            continue;
        };
        let key = (sid, member_use, mid);
        if let Some(&i) = index.get(&key) {
            rows[i].n_elements += 1;
            continue;
        }
        index.insert(key, rows.len());
        let rank = s_member_rank_by_kihon(shape, member_use, &mat.name);
        rows.push(PrepWidthThicknessRow {
            section: sid,
            section_name: sec.name.clone(),
            member_use,
            material: mat.name.clone(),
            n_elements: 1,
            max_ratio: max_width_thickness(shape),
            rank: rank.as_ref().ok().copied(),
            reason: rank.err(),
        });
    }
    rows
}

fn build_prep_member_stiffness(
    model: &Model,
) -> Result<(Vec<PrepMemberStiffnessRow>, usize), String> {
    use sepika_core::model::ElementKind;
    let candidates = model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, ElementKind::Beam) && e.nodes.len() >= 2)
        .count();

    let mut rows = Vec::new();
    for e in &model.elements {
        if !matches!(e.kind, ElementKind::Beam) || e.nodes.len() < 2 {
            continue;
        }
        let Some(sec) = model.element_section(e) else {
            continue;
        };
        if sec.ensure_properties_resolved().is_err() {
            continue;
        }
        let factors = sepika_element::frame::beam::stiffness_breakdown(model, e)?;
        if sec.rc_frame_use().is_none()
            && factors.slab == 1.0
            && factors.wall_girder == 1.0
            && factors.wall_composite.is_none()
        {
            continue;
        }
        let beam = sepika_element::frame::beam::BeamElement::try_new(e, model)?;
        let uses_weak_axis = factors.wall_composite.is_some_and(|bending| {
            bending.axis == sepika_element::frame::beam::WallGirderMomentAxis::SectionZ
        });
        rows.push(PrepMemberStiffnessRow {
            elem: e.id,
            kind: sepika_design_jp::MemberKind::of_element(e, model),
            section_name: sec.name.clone(),
            material: model
                .element_material(e)
                .map(|m| m.name.clone())
                .unwrap_or_else(|| "未割当".into()),
            slab_factor: factors.slab,
            wall_girder_axial_factor: factors.wall_girder,
            wall_composite: factors.wall_composite.is_some(),
            uses_weak_axis,
            section_area: sec.area,
            section_inertia: if uses_weak_axis { sec.iz } else { sec.iy },
            effective_inertia: Some(if uses_weak_axis { beam.iy } else { beam.iz }),
            effective_area: Some(beam.a),
            flexural_inertia_mm4: Some([beam.iz, beam.iy]),
            shear_areas_mm2: Some([beam.as_y, beam.as_z]),
        });
    }
    Ok((rows, candidates))
}

fn build_prep_load_cases(model: &Model) -> Vec<PrepLoadCaseRow> {
    model
        .load_cases
        .iter()
        .map(|lc| PrepLoadCaseRow {
            name: lc.name.clone(),
            kind: lc.kind,
            n_nodal: lc.nodal.len(),
            n_member: lc.member.len(),
            sum_force: sepika_load::resultant::total_force_n(lc),
        })
        .collect()
}

/// 断面形状の表示名。
fn section_shape_label(shape: &sepika_core::section_shape::SectionShape) -> &'static str {
    use sepika_core::section_shape::SectionShape;
    match shape {
        SectionShape::RcBeamRect { .. } => "RC 矩形梁",
        SectionShape::RcColumnRect { .. } => "RC 矩形柱",
        SectionShape::RcColumnCircle { .. } => "RC 円形柱",
        SectionShape::RcWall { .. } => "RC 壁",
        SectionShape::RcSlab { .. } => "RC スラブ",
        SectionShape::SteelH { .. } => "H 形鋼",
        SectionShape::SteelBox { .. } => "角形鋼管",
        SectionShape::SteelPipe { .. } => "円形鋼管",
        SectionShape::SteelAngle { .. } => "山形鋼",
        SectionShape::SteelChannel { .. } => "溝形鋼",
        SectionShape::SteelTee { .. } => "T 形鋼",
        SectionShape::SteelFlatBar { .. } => "平鋼",
        SectionShape::SteelRoundBar { .. } => "丸鋼",
    }
}

/// 鉛直な柱の要素 ID、支持床数、積載荷重の低減率を返す。所属階が未設定なら支持床数は 0。
pub fn column_live_load_factors(model: &Model) -> Vec<(ElemId, usize, f64)> {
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
            if !sepika_core::geom::is_vertical_pair(model.nodes[ni].coord, model.nodes[nj].coord) {
                return None;
            }
            let floors = sepika_load::live_load::floors_supported_by_column(model, e, &node_story);
            let factor = sepika_load::live_load::column_live_load_reduction(floors);
            Some((e.id, floors, factor))
        })
        .collect()
}
