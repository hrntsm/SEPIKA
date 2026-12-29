//! モデル全体を束ねる集約型。
//!
//! - [`ElemAttrs`] — 要素の側テーブル属性スナップショット（undo 用）。
//! - [`Model`] — 構造モデル全体（節点・要素・断面・材料・階・荷重等）。

use super::*;

const WALL_ATTR_LABEL: &str = "壁属性（開口・耐震スリット・仕上げ）";
const STEEL_DESIGN_ATTR_LABEL: &str = "鉄骨部材の検定属性";
const RC_BEAM_LONG_SHEAR_CRACKING_LABEL: &str = "RC梁の長期せん断ひび割れ許容";
const MEMBER_HYSTERESIS_ATTR_LABEL: &str = "部材の履歴則指定";
const GIRDER_SLAB_LABEL: &str = "大梁のスラブ取付き";
const MEMBER_END_SECTION_LABEL: &str = "部材の端部断面";
const BRACE_JOINT_LABEL: &str = "ブレースの接合部";
const COLUMN_BASE_LABEL: &str = "柱下端の柱脚";
const SPLICE_LABEL: &str = "鉄骨部材の継手位置";
const RC_MEMBER_CUTOFF_LABEL: &str = "RC部材の打切り長さ";
const ELASTIC_MEMBER_LABEL: &str = "部材の弾性解析条件";
const SLIT_FACTORS_LABEL: &str = "完全スリット付き部材の剛性倍率";
const DAMPER_ATTR_LABEL: &str = "制振ダンパー属性";

macro_rules! for_each_elem_attr_collection {
    ($visit:ident) => {
        $visit!(wall_attrs, elem, WALL_ATTR_LABEL);
        $visit!(steel_design_attrs, elem, STEEL_DESIGN_ATTR_LABEL);
        $visit!(
            rc_beam_long_shear_cracking,
            elem,
            RC_BEAM_LONG_SHEAR_CRACKING_LABEL
        );
        $visit!(member_hysteresis_attrs, elem, MEMBER_HYSTERESIS_ATTR_LABEL);
        $visit!(girder_slabs, elem, GIRDER_SLAB_LABEL);
        $visit!(member_end_sections, elem, MEMBER_END_SECTION_LABEL);
        $visit!(member_bases, elem, COLUMN_BASE_LABEL);
        $visit!(member_splices, elem, SPLICE_LABEL);
        $visit!(brace_joints, elem, BRACE_JOINT_LABEL);
        $visit!(rc_member_cutoffs, elem, RC_MEMBER_CUTOFF_LABEL);
        $visit!(elastic_members, elem, ELASTIC_MEMBER_LABEL);
        $visit!(slit_factors, elem, SLIT_FACTORS_LABEL);
        $visit!(damper_attrs, elem, DAMPER_ATTR_LABEL);
        $visit!(load_cfg);
    };
}

/// 強軸曲げ剛性に考慮するスラブの取付き。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SlabAttachment {
    OneSide,
    BothSides,
}

impl SlabAttachment {
    pub fn factor(self) -> f64 {
        match self {
            Self::OneSide => 1.5,
            Self::BothSides => 2.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GirderSlabSetting {
    pub elem: ElemId,
    pub sides: Option<SlabAttachment>,
    /// 取付きによる強軸曲げ剛性の直接倍率。省略時は取付き側数の既定値。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bending_factor: Option<f64>,
    pub perimeter: PerimeterMode,
}

impl GirderSlabSetting {
    pub fn factor(self) -> f64 {
        self.bending_factor
            .unwrap_or_else(|| self.sides.map_or(1., SlabAttachment::factor))
    }
    pub fn valid_factor(self) -> bool {
        self.bending_factor
            .is_none_or(|v| self.sides.is_some() && v.is_finite() && v > 0.)
    }
}

/// 外周スラブの出。左右は平面図で大梁の i 端から j 端を見る向き。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PerimeterMode {
    #[default]
    Auto,
    Off,
    FullLeft,
    FullRight,
}

/// 長期せん断ひび割れを許容するRC梁の指定。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RcBeamLongShearCracking {
    pub elem: ElemId,
}

/// 1 つの要素に紐づく側テーブル属性のスナップショット。要素の削除・挿入
/// （[`Model::take_elem_attrs`] / [`Model::restore_elem_attrs`]）で属性の
/// 退避・復元に用いる（undo 用の一時保持。直列化はしない）。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ElemAttrs {
    /// 元の配列位置と壁属性。
    pub wall: Vec<(usize, WallAttr)>,
    /// 元の配列位置と鉄骨部材の検定属性。
    pub steel_design: Vec<(usize, SteelDesignAttr)>,
    /// 元の配列位置とRC梁の長期せん断ひび割れ許容指定。
    pub rc_beam_long_shear_cracking: Vec<(usize, RcBeamLongShearCracking)>,
    /// 元の配列位置と部材の履歴則指定。
    pub hysteresis: Vec<(usize, MemberHysteresisAttr)>,
    pub girder_slabs: Vec<(usize, GirderSlabSetting)>,
    /// 元の配列位置と両端の断面指定。
    pub end_sections: Vec<(usize, MemberEndSections)>,
    pub column_bases: Vec<(usize, MemberBase)>,
    pub splices: Vec<(usize, MemberSplices)>,
    pub brace_joints: Vec<(usize, BraceJoints)>,
    pub rc_member_cutoffs: Vec<(usize, RcMemberCutoff)>,
    pub elastic_members: Vec<(usize, ElasticMember)>,
    pub slit_factors: Vec<(usize, SlitFactors)>,
    /// 元の配列位置と制振ダンパー属性。
    pub damper: Vec<(usize, DamperAttr)>,
    /// 削除前の配列位置と付加線重量 [N/mm]。
    pub extra_line_weight: Vec<(usize, f64)>,
    pub weight_assignments: Vec<(usize, WeightAssignment)>,
    /// 削除前の配列位置と仕上げ面重量 [N/mm²]。
    pub finish_area_weight: Vec<(usize, f64)>,
    /// 削除前の配列位置とダンパー総重量 \[N\]。
    pub damper_weight: Vec<(usize, f64)>,
}

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
pub enum StoryLinkItem {
    Section,
    Rotations,
    MemberLoads,
}

impl StoryLinkItem {
    pub fn label(self) -> &'static str {
        match self {
            Self::Section => "断面割当",
            Self::Rotations => "材端の個別回転",
            Self::MemberLoads => "手入力部材荷重",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct StoryLink {
    pub source: ElemId,
    pub target: ElemId,
    pub item: StoryLinkItem,
    pub active: bool,
}

#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    /// 作図時の追従関係。解析の多点拘束とは独立。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layout_rules: Vec<LayoutRule>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub story_links: Vec<StoryLink>,
    /// 建物部材の取付条件。解析用の区間と交差節点は保存しない。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub frame_connections: Vec<FrameConnection>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub girder_runs: Vec<GirderRun>,
    /// 作業モデルで解決した各分割材の検定位置 ξ と断面。剛性には使用しない。
    #[serde(skip)]
    pub girder_run_checks: std::collections::BTreeMap<ElemId, Vec<(f64, SectionId)>>,
    /// 断面符号ごとの小梁端部接合条件。未登録の符号は接合部未検定。
    #[serde(default)]
    pub secondary_beam_bolts: std::collections::BTreeMap<String, SecondaryBeamBoltConnection>,
    /// 質点系骨格の任意の手動同定区間。
    #[serde(default)]
    pub lumped_skeleton_intervals: Vec<LumpedSkeletonInterval>,
    #[serde(default)]
    pub post_design_inputs: Vec<PostDesignInput>,
    /// 小梁に直接載る壁・手すり等の付加固定荷重。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub secondary_line_weights: Vec<SecondaryLineWeight>,
    #[serde(default, skip_serializing_if = "WeightSettings::is_empty")]
    pub weight_settings: WeightSettings,
    #[serde(default, skip_serializing_if = "Foundations::is_empty")]
    pub foundations: Foundations,
    pub nodes: Vec<Node>,
    pub elements: Vec<ElementData>,
    pub sections: Vec<Section>,
    pub materials: Vec<Material>,
    #[serde(default, skip_serializing_if = "MaterialPlan::is_empty")]
    pub material_plan: MaterialPlan,
    pub stories: Vec<Story>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub story_plans: Vec<StoryPlan>,
    /// 通り芯（各通りを識別するための呼称。[`AxisGroup`]）。**構造計算には
    /// 用いない**表示・識別専用のデータで、解析結果・設計結果には影響しない。
    #[serde(default)]
    pub axes: Vec<AxisGroup>,
    pub floor_regions: Vec<FloorRegion>,
    pub constraints: Vec<Constraint>,
    pub load_cases: Vec<LoadCase>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub floor_load_sets: std::collections::BTreeMap<String, FloorLoadSet>,
    pub combinations: Vec<LoadCombination>,
    /// 終局需要と増分初期重力に用いる保存長期組合せの添字。未指定は未検定。
    pub ultimate_gravity_combination: Option<usize>,
    /// 立体時刻歴応答解析の振動ケース（実行時に upsert。静的荷重ケースとは別）。
    #[serde(default)]
    pub vibration_cases: Vec<VibrationCase>,
    /// 質点系時刻歴応答解析の振動ケース。
    #[serde(default)]
    pub lumped_vibration_cases: Vec<LumpedVibrationCase>,
    /// 階の自動生成が作る剛床代表節点（慣性力重心に置く仮想節点）の ID。
    /// 構造節点と区別するために保持し、再生成時に再利用する。
    #[serde(default)]
    pub generated_masters: Vec<NodeId>,
    /// 階生成に使ったダンパー指定と質量配置。未生成は `None`、指定なしの生成は空の記録。
    #[serde(default)]
    pub damper_mass_generation: Option<DamperMassGeneration>,
    /// 動的解析の質量モデルの方式（[`MassMethod`]）。
    #[serde(default)]
    pub mass_method: MassMethod,
    /// 剛性計算用の床スラブ厚 `[mm]`（建物全体で一律。スラブ協力幅による梁剛性
    /// 増大の算定に用いる。RC 規準）。0 以下でスラブ協力幅による梁剛性増大を無効化（既定）。
    #[serde(default)]
    pub slab_thickness: f64,
    /// 自重算定の付加設定（鉄骨重量割増率・部材付加線重量）。`None` は既定値。
    #[serde(default)]
    pub load_cfg: Option<LoadCfg>,
    /// 壁要素の付帯属性（開口・柱際スリット）。
    #[serde(default)]
    pub wall_attrs: Vec<WallAttr>,
    /// 複数開口の取り扱い（建物一律。耐震壁の開口。RC 規準）。
    /// 剛性の開口低減・耐震壁判定・検定への開口供給に適用する
    /// （自重控除は常に生の開口面積和）。既定は「等価開口とする」。
    #[serde(default)]
    pub multi_opening_mode: MultiOpeningMode,
    /// 応力解析の計算条件（令82条の応力解析。長期軸力を負担させない部材の指定）。
    #[serde(default)]
    pub stress_cfg: StressAnalysisCfg,
    /// S 造部材の座屈・横補剛の検定用属性。
    #[serde(default)]
    pub steel_design_attrs: Vec<SteelDesignAttr>,
    /// 長期せん断ひび割れを許容するRC梁。未指定の梁では許容しない。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rc_beam_long_shear_cracking: Vec<RcBeamLongShearCracking>,
    /// 大梁のスラブ取付き。未指定の強軸曲げ剛性倍率は 1.0。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub girder_slabs: Vec<GirderSlabSetting>,
    /// 部材の履歴則の個別指定（各履歴則の原典）。
    /// 採用する履歴則は解析種別と部材に対して解決する。
    #[serde(default)]
    pub member_hysteresis_attrs: Vec<MemberHysteresisAttr>,
    /// 柱・大梁の i 端・j 端断面。未指定端は中央断面を使う。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_end_sections: Vec<MemberEndSections>,
    /// 階・大梁符号ごとの端部等断面とハンチの作図条件。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub girder_profiles: Vec<GirderEndProfile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub column_bases: Vec<ColumnBaseSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub section_bases: Vec<SectionBase>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_bases: Vec<MemberBase>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub section_splices: Vec<SectionSplice>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_splices: Vec<MemberSplices>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub brace_joints: Vec<BraceJoints>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edge_slabs: Vec<EdgeSlab>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub beam_layouts: Vec<BeamLayout>,
    /// RC柱・大梁の主筋打切り長さの明示指定 [mm]。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rc_member_cutoffs: Vec<RcMemberCutoff>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elastic_members: Vec<ElasticMember>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub slit_factors: Vec<SlitFactors>,
    /// 制振ダンパー要素（`ElementKind::Damper`）の特性（各制振部材の力学モデル）。
    #[serde(default)]
    pub damper_attrs: Vec<DamperAttr>,
    /// 所属未割当の小梁（`rebuild_floor_regions` でどの床領域にも入らなかったもの）。
    #[serde(default)]
    pub unassigned_beams: Vec<SecondaryMember>,
    /// 所属未割当の間柱（`rebuild_wall_regions` でどの壁領域にも入らなかったもの）。
    #[serde(default)]
    pub unassigned_posts: Vec<SecondaryMember>,
    /// 名前付き制振ダンパー定義（プリセットライブラリ）。`ElemId` への参照を
    /// 持たないため、要素の追加・削除に伴う ID 繰上げ／繰下げ（`shift_elem_attr_refs`・
    /// `take_elem_attrs`・`restore_elem_attrs`）の対象外。部材への割当は
    /// `DamperDef::props` の値コピー（`Model::damper_attrs` へ追加）で行う。
    #[serde(default)]
    pub damper_defs: Vec<DamperDef>,
    /// 梁（水平材）のねじり剛性の扱い（建物一律。既定は i 端ねじれ解放）。
    /// フィールド無しは既定＝`ReleaseIEnd` で補完される。
    #[serde(default)]
    pub girder_torsion: GirderTorsionMode,
    /// 仕口パネル（柱梁接合部パネル）のモデル化（建物一律。既定はモデル化する）。
    /// フィールド無しは既定＝`Model` で補完される。
    #[serde(default)]
    pub panel_zone: PanelZoneMode,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub panel_overrides: Vec<(NodeId, PanelZoneMode)>,
    /// 壁領域（壁版と付属間柱のグループ）。フィールド無しは空として補完。
    #[serde(default)]
    pub wall_regions: Vec<WallRegion>,
    /// 床板割当領域へ割り当てる版。フィールド無しは空。
    #[serde(default)]
    pub slabs: Vec<Slab>,
    /// 壁版割当領域へ割り当てる版。フィールド無しは空。
    #[serde(default)]
    pub wall_plates: Vec<WallPlate>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wall_layouts: Vec<WallLayout>,
    /// 床板割当領域。床領域を大梁・小梁で分割した閉領域で、床板 ID を参照する。
    /// フィールド無しは空として補完。
    #[serde(default)]
    pub floor_assignment_regions: FloorPlateAssignmentRegions,
    /// 壁版割当領域。壁領域を柱・梁・間柱で分割した閉領域で、壁版 ID を参照する。
    /// フィールド無しは空として補完。
    #[serde(default)]
    pub wall_assignment_regions: WallPlateAssignmentRegions,
    /// 新規二次部材へ割り当てる次の安定 ID。[`Model::alloc_secondary_member_id`] が
    /// 単調増加で払い出す。既存 ID の最大 + 1 以上を保つ。フィールド無しは 0。
    #[serde(default)]
    pub next_secondary_member_id: u32,
    /// 地震用重量の入力識別・算定値・生成出力。未生成は `None`。
    #[serde(default)]
    pub seismic_weight_generation: Option<SeismicWeightGeneration>,

    /// 壁の階重量生成方式。旧ファイル・未生成はNone（ケース方式へ推定しない）。
    #[serde(default)]
    pub wall_weight_generation: Option<WallWeightGenerationMode>,
    /// 一時壁展開モデルの生成元。保存モデルには含めない。
    #[serde(skip)]
    pub generated_wall_origins: std::collections::HashMap<ElemId, WallPlateId>,
    #[serde(skip)]
    pub dof_map: crate::dof::DofMap,
}

/// コレクション内の id が「配列添字 == id.index()」であることを検証する。
/// `coll` は配列名（例 "nodes"）、`id_name` は id 型名（例 "NodeId"）。
fn check_id_consistency<T>(
    items: &[T],
    coll: &str,
    id_name: &str,
    index_of: impl Fn(&T) -> usize,
    raw_of: impl Fn(&T) -> u32,
) -> Result<(), crate::error::CoreError> {
    use crate::error::CoreError;
    for (i, item) in items.iter().enumerate() {
        if index_of(item) != i {
            return Err(CoreError::IndexMismatch(format!(
                "{coll}[{i}] has {id_name}({})",
                raw_of(item)
            )));
        }
    }
    Ok(())
}

fn slab_node_refs(model: &Model, slab: &Slab) -> Vec<NodeId> {
    slab.boundary_nodes(model).unwrap_or_default()
}

fn wall_plate_node_refs(model: &Model, plate: &WallPlate) -> Vec<NodeId> {
    plate.boundary_nodes(model).unwrap_or_default()
}

impl Model {
    /// 形状算定の断面積と現在形状の一致を検証する。
    /// 断面積の未算定とカタログ・直接入力は面積の照合対象外。
    pub fn validate_section_properties(&self) -> Result<(), crate::error::CoreError> {
        for section in &self.sections {
            section
                .validate_shape_area()
                .map_err(crate::error::CoreError::InvalidInput)?;
        }
        Ok(())
    }

    /// 主架構線材の対応節点数を検査する。参照先と幾何の検査は含まない。
    pub fn validate_frame_node_counts(&self) -> Result<(), crate::error::CoreError> {
        for element in &self.elements {
            element.validate_frame_node_count()?;
        }
        Ok(())
    }

    /// 識別番号が一致する荷重ケースが一件の場合に、その一覧上の位置を返す。
    pub fn load_case_index(&self, id: LoadCaseId) -> Option<usize> {
        let mut matches = self
            .load_cases
            .iter()
            .enumerate()
            .filter(|(_, case)| case.id == id);
        let (index, _) = matches.next()?;
        matches.next().is_none().then_some(index)
    }

    /// 識別番号が一致する荷重ケースが一件の場合に、そのケースを返す。
    pub fn load_case(&self, id: LoadCaseId) -> Option<&LoadCase> {
        self.load_case_index(id)
            .map(|index| &self.load_cases[index])
    }

    /// 未使用の荷重ケース番号を返す。全て使用済みなら `None`。
    pub fn next_load_case_id(&self) -> Option<LoadCaseId> {
        match self.load_cases.iter().map(|case| case.id.0).max() {
            None => Some(LoadCaseId(0)),
            Some(max) => max.checked_add(1).map(LoadCaseId).or_else(|| {
                let used: std::collections::HashSet<_> =
                    self.load_cases.iter().map(|case| case.id).collect();
                (0..max).map(LoadCaseId).find(|id| !used.contains(id))
            }),
        }
    }

    /// 重複する荷重ケースの識別番号があれば、その番号を含む診断を返す。
    /// 欠番と一覧の並び順は制限しない。
    pub fn validate_load_case_ids(&self) -> Result<(), String> {
        let mut seen = std::collections::HashSet::with_capacity(self.load_cases.len());
        for case in &self.load_cases {
            if !seen.insert(case.id) {
                return Err(format!("荷重ケース番号 {} が重複しています", case.id.0));
            }
        }
        Ok(())
    }

    /// 準備・解析前に標準地震ケースへの手入力混在や同名重複を検査する。
    pub fn validate_standard_seismic_cases(&self) -> Result<(), String> {
        let mut seen = [false; 2];
        for case in &self.load_cases {
            if let Some(axis) = super::standard_seismic_case_axis(&case.name) {
                if std::mem::replace(&mut seen[axis], true) {
                    return Err(format!(
                        "標準地震荷重ケース「{}」が重複しています",
                        case.name
                    ));
                }
                case.validate_standard_seismic_loads()?;
            }
        }
        Ok(())
    }

    /// 節点・要素・断面・材料・階・床/壁領域・床板/壁版の添字 ID と、
    /// 主架構・二次部材・版・領域・通り芯・階・拘束・荷重・部材別重量・生成記録の参照を検査する。
    /// 壁属性の参照先は壁要素に限る。二次部材 ID と荷重ケース番号は一意性だけを要求する。
    /// 未割当 `None`・断面用途・幾何・入力完成度は検査しない。
    pub fn validate_reference_ids(&self) -> Result<(), crate::error::CoreError> {
        if !self.layout_rules.is_empty() {
            self.layout_order()
                .map_err(crate::error::CoreError::InvalidInput)?;
        }
        let mut targets = std::collections::HashSet::new();
        let sources: std::collections::HashSet<_> = self
            .story_links
            .iter()
            .filter(|l| l.active)
            .map(|l| (l.source, l.item))
            .collect();
        for link in &self.story_links {
            if link.source == link.target
                || link.source.index() >= self.elements.len()
                || link.target.index() >= self.elements.len()
                || !targets.insert((link.target, link.item))
                || (link.active && sources.contains(&(link.target, link.item)))
            {
                return Err(crate::error::CoreError::InvalidInput(
                    "基準階の部材参照・重複・多段連動を確認してください".into(),
                ));
            }
        }
        self.validate_member_settings()
            .map_err(crate::error::CoreError::InvalidInput)?;
        for row in &self.wall_layouts {
            if self
                .wall_plates
                .get(row.id.index())
                .is_none_or(|p| p.id != row.id)
            {
                return Err(crate::error::CoreError::DanglingRef(format!(
                    "壁詳細 → 壁版 #{}",
                    row.id.0
                )));
            }
        }
        use crate::error::CoreError;

        for slab in &self.slabs {
            if let SlabDatum::Beam(support) = slab.plate.datum {
                if self
                    .slab_assignment_region(slab.id)
                    .is_none_or(|r| !r.boundary.iter().any(|e| e.support == support))
                {
                    return Err(CoreError::DanglingRef(format!(
                        "床板 {} の基準梁が支持辺にありません",
                        slab.id.0
                    )));
                }
            }
        }
        let mut grouped = std::collections::HashSet::new();
        for layout in &self.beam_layouts {
            if !(1..=11).contains(&layout.slots.len())
                || layout.slots.iter().all(Option::is_none)
                || layout.boundary.len() < 3
                || layout
                    .supports()
                    .any(|s| self.support_member_axis(s).is_none())
                || layout.slots.iter().flatten().any(|&id| {
                    !grouped.insert(id)
                        || self
                            .secondary_member(id)
                            .is_none_or(|b| b.kind != SecondaryMemberKind::Beam)
                })
            {
                return Err(CoreError::DanglingRef(
                    "小梁の等分グループの位置または支持先".into(),
                ));
            }
        }
        for slab in &self.edge_slabs {
            if self.section(slab.section).is_none()
                || slab.supports().any(|id| self.element(id).is_none())
            {
                return Err(CoreError::DanglingRef(format!(
                    "張出し床板 #{} の支持梁または床断面",
                    slab.beam.0
                )));
            }
        }
        self.validate_splice_refs()
            .map_err(CoreError::InvalidInput)?;
        self.validate_load_case_ids()
            .map_err(CoreError::DuplicateId)?;
        check_id_consistency(&self.nodes, "nodes", "NodeId", |n| n.id.index(), |n| n.id.0)?;
        check_id_consistency(
            &self.elements,
            "elements",
            "ElemId",
            |e| e.id.index(),
            |e| e.id.0,
        )?;

        for elem in &self.elements {
            for &nid in &elem.nodes {
                if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                    return Err(CoreError::DanglingRef(format!(
                        "Elem {} -> Node {}",
                        elem.id.0, nid.0
                    )));
                }
            }
            if let Some(sid) = elem.section {
                if sid.index() >= self.sections.len() || self.sections[sid.index()].id != sid {
                    return Err(CoreError::DanglingRef(format!(
                        "Elem {} -> Section {}",
                        elem.id.0, sid.0
                    )));
                }
            }
        }

        self.validate_wall_attr_refs()?;
        self.validate_steel_design_attr_refs()?;
        let mut seen_slabs = std::collections::HashSet::new();
        for attr in &self.girder_slabs {
            if !attr.valid_factor() {
                return Err(crate::error::CoreError::InvalidInput(format!(
                    "大梁 #{} のスラブ倍率は取付きの指定と正の有限値が必要です",
                    attr.elem.0
                )));
            }
            if !self.is_girder(attr.elem)
                || (attr.sides.is_some() && !self.is_rc_rect_girder(attr.elem))
            {
                return Err(crate::error::CoreError::DanglingRef(format!(
                    "{GIRDER_SLAB_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
            if !seen_slabs.insert(attr.elem) {
                return Err(crate::error::CoreError::DuplicateId(format!(
                    "{GIRDER_SLAB_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
        }
        self.validate_rc_beam_long_shear_cracking_refs()?;
        self.validate_member_weight_refs()?;
        self.validate_member_hysteresis_attr_refs()?;
        self.validate_member_end_section_ids()?;
        self.validate_damper_attr_refs()?;

        for sec in &self.sections {
            for (role, mid) in [
                ("Material", sec.material),
                ("RebarMaterial", sec.rebar_material),
                ("ShearRebarMaterial", sec.shear_rebar_material),
            ] {
                if let Some(mid) = mid {
                    if mid.index() >= self.materials.len() || self.materials[mid.index()].id != mid
                    {
                        return Err(CoreError::DanglingRef(format!(
                            "Section {} -> {role} {}",
                            sec.id.0, mid.0
                        )));
                    }
                }
            }
        }

        check_id_consistency(
            &self.stories,
            "stories",
            "StoryId",
            |s| s.id.index(),
            |s| s.id.0,
        )?;
        let check_node = |owner: &str, id: NodeId| {
            if self.nodes.get(id.index()).is_none_or(|node| node.id != id) {
                return Err(CoreError::DanglingRef(format!("{owner} -> Node {}", id.0)));
            }
            Ok(())
        };
        let check_story = |owner: &str, id: StoryId| {
            if self
                .stories
                .get(id.index())
                .is_none_or(|story| story.id != id)
            {
                return Err(CoreError::DanglingRef(format!("{owner} -> Story {}", id.0)));
            }
            Ok(())
        };
        let check_constraint = |owner: &str, constraint: &Constraint| {
            match constraint {
                Constraint::RigidDiaphragm {
                    story,
                    master,
                    slaves,
                    ..
                } => {
                    check_story(&format!("{owner} RigidDiaphragm.story"), *story)?;
                    check_node(&format!("{owner} RigidDiaphragm.master"), *master)?;
                    for (index, &slave) in slaves.iter().enumerate() {
                        check_node(&format!("{owner} RigidDiaphragm.slaves[{index}]"), slave)?;
                    }
                }
                Constraint::RigidLink { master, slaves, .. } => {
                    check_node(&format!("{owner} RigidLink.master"), *master)?;
                    for (index, &slave) in slaves.iter().enumerate() {
                        check_node(&format!("{owner} RigidLink.slaves[{index}]"), slave)?;
                    }
                }
                Constraint::Mpc { master, terms } => {
                    check_node(&format!("{owner} Mpc.master"), *master)?;
                    for (index, &(node, _, _)) in terms.iter().enumerate() {
                        check_node(&format!("{owner} Mpc.terms[{index}]"), node)?;
                    }
                }
            }
            Ok::<(), CoreError>(())
        };
        for node in &self.nodes {
            if let Some(story) = node.story {
                check_story(&format!("Node {}.story", node.id.0), story)?;
            }
        }
        for story in &self.stories {
            for (index, &node) in story.node_ids.iter().enumerate() {
                check_node(&format!("Story {}.node_ids[{index}]", story.id.0), node)?;
            }
        }
        for (index, constraint) in self.constraints.iter().enumerate() {
            check_constraint(&format!("constraints[{index}]"), constraint)?;
        }
        for case in &self.load_cases {
            for (index, load) in case.nodal.iter().enumerate() {
                check_node(&format!("LoadCase {}.nodal[{index}]", case.id.0), load.node)?;
                if let LoadSource::SeismicAi(story) = load.source {
                    check_story(&format!("LoadCase {}.nodal[{index}]", case.id.0), story)?;
                }
            }
        }
        for (index, &node) in self.generated_masters.iter().enumerate() {
            check_node(&format!("generated_masters[{index}]"), node)?;
        }
        if let Some(record) = &self.seismic_weight_generation {
            for (index, &(story, _)) in record.calculated_weights.iter().enumerate() {
                check_story(
                    &format!("SeismicWeightGeneration.calculated_weights[{index}]"),
                    story,
                )?;
            }
            for (index, constraint) in record.automatic_diaphragms.iter().enumerate() {
                check_constraint(
                    &format!("SeismicWeightGeneration.automatic_diaphragms[{index}]"),
                    constraint,
                )?;
            }
            for entry in &record.released_nodes {
                check_node("剛床解除の節点", entry.node)?;
            }
            for &(node, story) in &record.automatic_node_stories {
                check_node("自動所属の節点", node)?;
                check_story("自動所属の階", story)?;
            }
            for (index, &(node, _)) in record.automatic_master_restraints.iter().enumerate() {
                check_node(
                    &format!("SeismicWeightGeneration.automatic_master_restraints[{index}]"),
                    node,
                )?;
            }
        }
        for group in &self.axes {
            for axis in &group.axes {
                for &nid in &axis.nodes {
                    if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                        return Err(CoreError::DanglingRef(format!(
                            "Axis {}/{} -> Node {}",
                            group.name, axis.name, nid.0
                        )));
                    }
                }
            }
        }
        check_id_consistency(
            &self.floor_regions,
            "floor_regions",
            "FloorRegionId",
            |s| s.id.index(),
            |s| s.id.0,
        )?;
        for region in &self.floor_regions {
            for &nid in &region.boundary {
                if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                    return Err(CoreError::DanglingRef(format!(
                        "FloorRegion {} -> Node {}",
                        region.id.0, nid.0
                    )));
                }
            }
            for &sid in &region.slab_ids {
                if sid.index() >= self.slabs.len() || self.slabs[sid.index()].id != sid {
                    return Err(CoreError::DanglingRef(format!(
                        "FloorRegion {} -> Slab {}",
                        region.id.0, sid.0
                    )));
                }
            }
        }
        check_id_consistency(&self.slabs, "slabs", "SlabId", |s| s.id.index(), |s| s.id.0)?;
        check_id_consistency(
            &self.wall_plates,
            "wall_plates",
            "WallPlateId",
            |p| p.id.index(),
            |p| p.id.0,
        )?;
        check_id_consistency(
            &self.wall_regions,
            "wall_regions",
            "WallRegionId",
            |r| r.id.index(),
            |r| r.id.0,
        )?;
        for region in &self.wall_regions {
            for &pid in &region.wall_plate_ids {
                if pid.index() >= self.wall_plates.len() || self.wall_plates[pid.index()].id != pid
                {
                    return Err(CoreError::DanglingRef(format!(
                        "WallRegion {} -> WallPlate {}",
                        region.id.0, pid.0
                    )));
                }
            }
        }
        for region in &self.wall_regions {
            for &nid in &region.boundary {
                if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                    return Err(CoreError::DanglingRef(format!(
                        "WallRegion {} -> Node {}",
                        region.id.0, nid.0
                    )));
                }
            }
        }
        for slab in &self.slabs {
            if let Some(story) = slab.reference_story {
                if !self.stories.iter().any(|s| s.id == story) {
                    return Err(CoreError::DanglingRef(format!(
                        "床板 {} -> 基準階 {}",
                        slab.id.0, story.0
                    )));
                }
            }
            for nid in slab_node_refs(self, slab) {
                if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                    return Err(CoreError::DanglingRef(format!(
                        "Slab {} -> Node {}",
                        slab.id.0, nid.0
                    )));
                }
            }
            if let Some(sid) = slab.section() {
                if sid.index() >= self.sections.len() || self.sections[sid.index()].id != sid {
                    return Err(CoreError::DanglingRef(format!(
                        "Slab {} -> Section {}",
                        slab.id.0, sid.0
                    )));
                }
            }
        }
        for plate in &self.wall_plates {
            for nid in wall_plate_node_refs(self, plate) {
                if nid.index() >= self.nodes.len() || self.nodes[nid.index()].id != nid {
                    return Err(CoreError::DanglingRef(format!(
                        "WallPlate {} -> Node {}",
                        plate.id.0, nid.0
                    )));
                }
            }
            if let Some(sid) = plate.section {
                if sid.index() >= self.sections.len() || self.sections[sid.index()].id != sid {
                    return Err(CoreError::DanglingRef(format!(
                        "WallPlate {} -> Section {}",
                        plate.id.0, sid.0
                    )));
                }
            }
        }
        check_id_consistency(
            &self.sections,
            "sections",
            "SectionId",
            |s| s.id.index(),
            |s| s.id.0,
        )?;
        check_id_consistency(
            &self.materials,
            "materials",
            "MaterialId",
            |m| m.id.index(),
            |m| m.id.0,
        )?;

        for w in &self.secondary_line_weights {
            if !self.beams().any(|b| b.id == w.member) {
                return Err(CoreError::DanglingRef(format!(
                    "付加線重量 -> 小梁 {}",
                    w.member.0
                )));
            }
        }
        for sm in self.beams().chain(self.posts()) {
            if let Some(sid) = sm.section {
                if self
                    .sections
                    .get(sid.index())
                    .is_none_or(|section| section.id != sid)
                {
                    return Err(CoreError::DanglingRef(format!(
                        "SecondaryMemberId({}) {:?} -> Section {}",
                        sm.id.0, sm.kind, sid.0
                    )));
                }
            }
        }

        {
            use std::collections::HashSet;
            let mut seen_ids = HashSet::new();
            for sm in self.beams().chain(self.posts()) {
                if !seen_ids.insert(sm.id) {
                    return Err(CoreError::DanglingRef(format!(
                        "二次部材の安定 ID が重複しています（{:?}）",
                        sm.id
                    )));
                }
            }
        }

        Ok(())
    }

    pub fn validate(&self) -> Result<(), crate::error::CoreError> {
        self.validate_impl(crate::panel_zone::PanelValidation::Analysis)
    }

    /// プロジェクトの保存モデルを検証する。正方形等厚鋼管パネルの剛性の適用条件は解析時に検証する。
    pub fn validate_for_project_load(&self) -> Result<(), crate::error::CoreError> {
        self.validate_impl(crate::panel_zone::PanelValidation::ProjectLoad)
    }

    fn validate_impl(
        &self,
        panel_validation: crate::panel_zone::PanelValidation,
    ) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;

        self.validate_reference_ids()?;
        self.material_plan
            .validate(self)
            .map_err(CoreError::InvalidInput)?;
        self.validate_story_plans()
            .map_err(CoreError::InvalidInput)?;
        self.validate_column_bases()
            .map_err(CoreError::InvalidInput)?;
        self.foundations
            .validate(self)
            .map_err(CoreError::InvalidInput)?;
        self.validate_wall_primary_materials()
            .map_err(CoreError::InvalidInput)?;
        self.validate_frame_node_counts()?;
        self.validate_section_uses()?;
        self.validate_section_properties()?;
        for section in &self.sections {
            if let Some(shape) = &section.shape {
                let material = |id: crate::ids::MaterialId| &self.materials[id.index()];
                shape
                    .validate_rebar_size_materials(
                        section.rebar_material.map(material),
                        section.shear_rebar_material.map(material),
                    )
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!("断面{}の{reason}", section.name))
                    })?;
            }
        }
        self.validate_member_load_extents()
            .map_err(CoreError::InvalidInput)?;

        self.validate_damper_weights()
            .map_err(CoreError::InvalidInput)?;

        crate::panel_zone::validate_explicit_panel_connections(self, panel_validation)
            .map_err(CoreError::InvalidInput)?;

        if !self.stories.is_empty() {
            let errors = self.story_level_input_diagnostics();
            if !errors.is_empty() {
                return Err(CoreError::InvalidInput(errors.join("\n")));
            }
        }
        {
            let mut seen: std::collections::HashSet<Vec<u32>> = std::collections::HashSet::new();
            for region in &self.floor_regions {
                if region.boundary.is_empty() {
                    continue;
                }
                let mut key: Vec<u32> = region.boundary.iter().map(|n| n.0).collect();
                key.sort_unstable();
                key.dedup();
                if !seen.insert(key) {
                    return Err(CoreError::DuplicateId(format!(
                        "FloorRegion {} は他の領域と同じ境界を持つ",
                        region.id.0
                    )));
                }
            }
        }
        {
            let mut owner: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
            for region in &self.wall_regions {
                let mut seen_here = std::collections::HashSet::new();
                for &pid in &region.wall_plate_ids {
                    if !seen_here.insert(pid) {
                        return Err(CoreError::DuplicateId(format!(
                            "WallRegion {} wall_plate_ids has WallPlateId({})",
                            region.id.0, pid.0
                        )));
                    }
                    if let Some(&other) = owner.get(&pid.0) {
                        if other != region.id.0 {
                            return Err(CoreError::DuplicateId(format!(
                                "WallPlate {} は複数の WallRegion（{}・{}）から参照されている",
                                pid.0, other, region.id.0
                            )));
                        }
                    }
                    owner.insert(pid.0, region.id.0);
                }
            }
        }
        {
            let mut seen: std::collections::HashSet<Vec<u32>> = std::collections::HashSet::new();
            for region in &self.wall_regions {
                if region.boundary.is_empty() {
                    continue;
                }
                let mut key: Vec<u32> = region.boundary.iter().map(|n| n.0).collect();
                key.sort_unstable();
                key.dedup();
                if !seen.insert(key) {
                    return Err(CoreError::DuplicateId(format!(
                        "WallRegion {} は他の領域と同じ境界を持つ",
                        region.id.0
                    )));
                }
            }
        }
        {
            let mut owner: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
            for region in &self.floor_regions {
                let mut seen_here = std::collections::HashSet::new();
                for &sid in &region.slab_ids {
                    if !seen_here.insert(sid) {
                        return Err(CoreError::DuplicateId(format!(
                            "FloorRegion {} slab_ids has SlabId({})",
                            region.id.0, sid.0
                        )));
                    }
                    if let Some(&other) = owner.get(&sid.0) {
                        if other != region.id.0 {
                            return Err(CoreError::DuplicateId(format!(
                                "Slab {} は複数の FloorRegion（{}・{}）から参照されている",
                                sid.0, other, region.id.0
                            )));
                        }
                    }
                    owner.insert(sid.0, region.id.0);
                }
            }
        }
        self.validate_secondary_member_anchor_ends()?;
        self.floor_assignment_regions.validate(self)?;
        self.wall_assignment_regions.validate(self)?;

        {
            let assigned: std::collections::HashSet<_> = self
                .floor_assignment_regions
                .regions
                .iter()
                .filter_map(|region| region.assignment.plate())
                .collect();
            for slab in &self.slabs {
                if !assigned.contains(&slab.id) {
                    return Err(CoreError::DanglingRef(format!(
                        "Slab {} はどの床板割当領域にも割り当てられていない",
                        slab.id.0
                    )));
                }
            }
        }
        {
            let mut seen: std::collections::HashSet<Vec<u32>> = std::collections::HashSet::new();
            for plate in &self.wall_plates {
                let Some(boundary) = plate.boundary_nodes(self) else {
                    continue;
                };
                if boundary.is_empty() {
                    continue;
                }
                let mut key: Vec<u32> = boundary.iter().map(|n| n.0).collect();
                key.sort_unstable();
                key.dedup();
                if !seen.insert(key) {
                    return Err(CoreError::DuplicateId(format!(
                        "WallPlate {} は他の壁版と同じ境界を持つ",
                        plate.id.0
                    )));
                }
            }
        }
        {
            let assigned: std::collections::HashSet<_> = self
                .wall_assignment_regions
                .regions
                .iter()
                .filter_map(|region| region.assignment.plate())
                .collect();
            for plate in &self.wall_plates {
                if !assigned.contains(&plate.id) {
                    return Err(CoreError::DanglingRef(format!(
                        "WallPlate {} はどの壁版割当領域にも割り当てられていない",
                        plate.id.0
                    )));
                }
            }
        }

        Ok(())
    }

    /// 節点 ID から節点を引く。存在しなければ `None`。
    ///
    /// `nodes[i].id == NodeId(i)`（節点の削除・挿入で `sepika-edit` が維持する
    /// 不変条件）を利用して添字で引くため O(1)。不変条件が崩れたモデルでも
    /// 正しく引けるよう、添字の ID が一致しない場合のみ線形探索へ落とす。
    ///
    /// **ID から実体を引くところは常にこのメソッドを使う**（各所での線形探索は、
    /// 不変条件が成り立つのに O(n) を払ううえ、探索規則が散らばる）。
    pub fn node(&self, id: NodeId) -> Option<&Node> {
        match self.nodes.get(id.index()) {
            Some(n) if n.id == id => Some(n),
            _ => self.nodes.iter().find(|n| n.id == id),
        }
    }

    /// 要素 ID から要素を引く。存在しなければ `None`。
    /// 引き方は [`Model::node`] と同じ（`elements[i].id == ElemId(i)`）。
    pub fn element(&self, id: ElemId) -> Option<&ElementData> {
        match self.elements.get(id.index()) {
            Some(e) if e.id == id => Some(e),
            _ => self.elements.iter().find(|e| e.id == id),
        }
    }

    /// 断面 ID から断面を引く。添字位置の同 ID を優先し、なければ同 ID の先頭を返す。
    /// 存在しなければ `None`。保存可能な添字 ID・参照の整合性は [`Self::validate_reference_ids`] で検査する。
    pub fn section(&self, id: SectionId) -> Option<&Section> {
        match self.sections.get(id.index()) {
            Some(s) if s.id == id => Some(s),
            _ => self.sections.iter().find(|s| s.id == id),
        }
    }

    /// 二次部材を安定 ID から引く。**ID は配列添字と一致しない**。
    pub fn secondary_member(&self, id: SecondaryMemberId) -> Option<&SecondaryMember> {
        self.beams().chain(self.posts()).find(|m| m.id == id)
    }

    /// 既存の二次部材 ID と衝突しない安定 ID を 1 つ払い出す。
    ///
    /// 全二次部材の最大 ID + 1 以上を返し、[`Model::next_secondary_member_id`] を進める。
    pub fn alloc_secondary_member_id(&mut self) -> SecondaryMemberId {
        let next = self
            .beams()
            .chain(self.posts())
            .map(|m| m.id.0.saturating_add(1))
            .max()
            .unwrap_or(0);
        self.next_secondary_member_id = self.next_secondary_member_id.max(next);
        let id = SecondaryMemberId(self.next_secondary_member_id);
        self.next_secondary_member_id = self.next_secondary_member_id.saturating_add(1);
        id
    }

    /// 床板割当領域を安定 ID から引く。ID は配列添字と一致しない。
    pub fn floor_assignment_region(
        &self,
        id: FloorPlateAssignmentRegionId,
    ) -> Option<&FloorPlateAssignmentRegion> {
        self.floor_assignment_regions.get(id)
    }

    /// 壁版割当領域を安定 ID から引く。ID は配列添字と一致しない。
    pub fn wall_assignment_region(
        &self,
        id: WallPlateAssignmentRegionId,
    ) -> Option<&WallPlateAssignmentRegion> {
        self.wall_assignment_regions.get(id)
    }

    /// 二次部材の検証。安定 ID 重複・アンカー参照・材軸位置範囲・支持グラフ循環・
    /// 片持ち自由端を [`validate_secondary_members`] で、主架構アンカーの実在を
    /// 要素参照で検証する。
    fn validate_secondary_member_anchor_ends(&self) -> Result<(), crate::error::CoreError> {
        self.validate_post_distances()
            .map_err(crate::error::CoreError::InvalidInput)?;
        let members: Vec<&SecondaryMember> = self.beams().chain(self.posts()).collect();
        crate::model::validate_secondary_members(&members)?;
        for sm in &members {
            {
                if let Some((a, b)) = self.secondary_member_end_points(sm) {
                    let actual = [
                        crate::geom::vec3::add(a, sm.end_offsets_mm[0]),
                        crate::geom::vec3::add(b, sm.end_offsets_mm[1]),
                    ];
                    let length = crate::geom::vec3::dist(actual[0], actual[1]);
                    if !actual.iter().flatten().all(|v| v.is_finite())
                        || !length.is_finite()
                        || length <= 0.0
                    {
                        return Err(crate::error::CoreError::InvalidInput(format!(
                            "二次部材 ID {} の実材軸長は有限な正値が必要です",
                            sm.id.0
                        )));
                    }
                }
            }
            let ends = sm.ends;
            for anchor in ends.anchors() {
                if let SupportMemberId::Primary(elem) = anchor.support {
                    if self.element(elem).is_none() {
                        return Err(crate::error::CoreError::DanglingRef(format!(
                            "SecondaryMember {} のアンカーが存在しない要素 ElemId({}) を参照している",
                            sm.id.0, elem.0
                        )));
                    }
                }
            }
        }
        Ok(())
    }

    /// 支持部材の材軸を `(始端座標, 終端座標)` `[mm]` で返す。
    /// 片持ち小梁・間柱は、支持端と自由端ベクトルを解決できれば `(支持端座標, 自由端座標)` を返す。
    /// 支持部材・アンカー・必要な構面方向が解決できない場合や、支持参照が循環する場合は `None`。
    pub fn support_member_axis(&self, id: SupportMemberId) -> Option<([f64; 3], [f64; 3])> {
        let mut visiting = std::collections::HashSet::new();
        self.support_member_axis_inner(id, &mut visiting)
    }

    /// アンカーが指す支持部材材軸上の点 `[mm]` を返す。支持部材が引けない場合は `None`。
    pub fn anchor_point(&self, anchor: SecondaryMemberAnchor) -> Option<[f64; 3]> {
        let mut visiting = std::collections::HashSet::new();
        self.anchor_point_inner(anchor, &mut visiting)
    }

    /// 支持部材の両端に一致するモデル節点を返す。対応する節点が無ければ `None`。
    pub fn support_member_nodes(&self, id: SupportMemberId) -> Option<[NodeId; 2]> {
        let (a, b) = self.support_member_axis(id)?;
        let tol = crate::geom::MEMBER_AXIS_TOL_MM;
        let find = |p: [f64; 3]| {
            self.nodes
                .iter()
                .find(|n| crate::geom::vec3::dist(n.coord, p) <= tol)
                .map(|n| n.id)
        };
        Some([find(a)?, find(b)?])
    }

    fn support_member_axis_inner(
        &self,
        id: SupportMemberId,
        visiting: &mut std::collections::HashSet<SecondaryMemberId>,
    ) -> Option<([f64; 3], [f64; 3])> {
        match id {
            SupportMemberId::Primary(elem) => {
                let e = self.element(elem)?;
                if e.validate_frame_node_count().is_err() || e.nodes.len() < 2 {
                    return None;
                }
                let a = self.node(*e.nodes.first()?)?.coord;
                let b = self.node(*e.nodes.last()?)?.coord;
                Some((a, b))
            }
            SupportMemberId::Secondary(sm) => {
                if !visiting.insert(sm) {
                    return None;
                }
                let member = self.secondary_member(sm)?;
                let axis = match member.ends {
                    SecondaryMemberEnds::Supported([a, b]) => Some((
                        self.anchor_point_inner(a, visiting)?,
                        self.anchor_point_inner(b, visiting)?,
                    )),
                    SecondaryMemberEnds::Cantilever {
                        support,
                        free_end_vector,
                    } => {
                        let p = self.anchor_point_inner(support, visiting)?;
                        let q = self.cantilever_free_point(member.kind, p, free_end_vector)?;
                        Some((p, q))
                    }
                    SecondaryMemberEnds::Detached([p0, p1]) => Some((p0, p1)),
                };
                visiting.remove(&sm);
                axis
            }
        }
    }

    fn anchor_point_inner(
        &self,
        anchor: SecondaryMemberAnchor,
        visiting: &mut std::collections::HashSet<SecondaryMemberId>,
    ) -> Option<[f64; 3]> {
        let (a, b) = self.support_member_axis_inner(anchor.support, visiting)?;
        let t = anchor.position;
        Some([
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ])
    }

    /// 支持部材境界（支持部材 ID ＋材軸区間）の座標を、境界の辺順に返す。
    /// 各辺は `(始点, 終点)`、辺 i の終点は辺 i+1 の始点と一致する。
    /// 支持部材が引けない辺があれば `None`。
    pub fn support_boundary_segments(
        &self,
        boundary: &[SupportBoundary],
    ) -> Option<Vec<([f64; 3], [f64; 3])>> {
        boundary
            .iter()
            .map(|edge| {
                let (a, b) = self.support_member_axis(edge.support)?;
                let at = |t| crate::geom::vec3::lerp(a, b, t);
                Some((at(edge.span[0]), at(edge.span[1])))
            })
            .collect()
    }

    /// 指定した節点が部材・節点荷重・階・床・拘束のいずれかから参照されているかを判定する。
    /// 参照中の節点を削除すると参照が壊れる（ダングリング）ため、削除前にこれで確認する。
    pub fn node_in_use(&self, id: NodeId) -> bool {
        self.elements.iter().any(|e| e.nodes.contains(&id))
            || self.stories.iter().any(|s| s.node_ids.contains(&id))
            || self.node_referenced_by_regions_or_plates(id)
    }

    /// 節点 `id` が床領域・床板・壁領域・壁版・二次部材・拘束・節点荷重・部材荷重位置の
    /// いずれかから参照されているか。
    /// 要素・階・節点自身の支点や質量は判定対象に含めない。
    pub fn node_referenced_by_regions_or_plates(&self, id: NodeId) -> bool {
        self.panel_overrides.iter().any(|(n, _)| *n == id)
            || self.foundations.at(id).is_some()
            || self
                .story_plans
                .iter()
                .flat_map(|p| p.groups.iter().flatten())
                .any(|g| g.nodes.contains(&id))
            || self
                .weight_settings
                .assignments
                .iter()
                .any(|a| matches!(a.scope,WeightScope::Node(n) if n==id))
            || self.load_cases.iter().any(|lc| {
                lc.nodal.iter().any(|nl| nl.node == id)
                    || lc
                        .member
                        .iter()
                        .flat_map(|l| l.extent.positions())
                        .any(|p| matches!(p,LoadPosition::Node(n) if *n==id))
            })
            || self.floor_regions.iter().any(|r| r.boundary.contains(&id))
            || self
                .slabs
                .iter()
                .any(|sl| slab_node_refs(self, sl).contains(&id))
            || self.wall_regions.iter().any(|r| r.boundary.contains(&id))
            || self
                .wall_plates
                .iter()
                .any(|p| wall_plate_node_refs(self, p).contains(&id))
            || self.constraints.iter().any(|c| match c {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    *master == id || slaves.contains(&id)
                }
                Constraint::Mpc { master, terms } => {
                    *master == id || terms.iter().any(|(n, _, _)| *n == id)
                }
            })
    }

    /// 通り芯・保存波形設定を除いた計算入力照合用モデルを返す。
    pub fn calculation_model(&self) -> Self {
        let mut model = self.clone();
        model.beam_layouts.clear();
        for edge in &mut model.edge_slabs {
            edge.group = None;
        }
        for sm in model
            .unassigned_beams
            .iter_mut()
            .chain(
                model
                    .floor_regions
                    .iter_mut()
                    .flat_map(|r| r.secondary_beams.iter_mut()),
            )
            .chain(model.unassigned_posts.iter_mut())
            .chain(
                model
                    .wall_regions
                    .iter_mut()
                    .flat_map(|r| r.posts.iter_mut()),
            )
        {
            sm.end_offsets_mm = if sm.kind == SecondaryMemberKind::Beam {
                sm.end_offsets_mm.map(|p| [0., 0., p[2]])
            } else {
                [[0.; 3]; 2]
            };
            sm.display_local_axis = None;
        }
        if !model
            .girder_profiles
            .iter()
            .any(|p| matches!(p.end, GirderEnd::Axis(_)))
        {
            model.axes.clear();
        }
        for slab in &mut model.slabs {
            slab.plate.fixed_reinforcement = None;
            slab.plate.top_reinforcement = None;
        }
        model.story_links.clear();
        model.layout_rules.clear();
        model.vibration_cases.clear();
        model.material_plan = MaterialPlan::default();
        model.section_splices.clear();
        model.member_splices.clear();
        model.brace_joints.clear();
        for rule in &mut model.girder_profiles {
            rule.splice = None;
        }
        model.lumped_vibration_cases.clear();
        model
    }

    pub fn eq_ignoring_dofmap(&self, other: &Self) -> bool {
        self.lumped_skeleton_intervals == other.lumped_skeleton_intervals
            && self.post_design_inputs == other.post_design_inputs
            && self.secondary_line_weights == other.secondary_line_weights
            && self.weight_settings == other.weight_settings
            && self.foundations == other.foundations
            && self.secondary_beam_bolts == other.secondary_beam_bolts
            && self.nodes == other.nodes
            && self.elements == other.elements
            && self.sections == other.sections
            && self.materials == other.materials
            && self.material_plan == other.material_plan
            && self.stories == other.stories
            && self.story_plans == other.story_plans
            && self.floor_regions == other.floor_regions
            && self.slabs == other.slabs
            && self.constraints == other.constraints
            && self.floor_load_sets == other.floor_load_sets
            && self.load_cases == other.load_cases
            && self.combinations == other.combinations
            && self.ultimate_gravity_combination == other.ultimate_gravity_combination
            && self.vibration_cases == other.vibration_cases
            && self.lumped_vibration_cases == other.lumped_vibration_cases
            && self.generated_masters == other.generated_masters
            && self.damper_mass_generation == other.damper_mass_generation
            && self.seismic_weight_generation == other.seismic_weight_generation
            && self.wall_weight_generation == other.wall_weight_generation
            && self.mass_method == other.mass_method
            && self.slab_thickness == other.slab_thickness
            && self.load_cfg == other.load_cfg
            && self.multi_opening_mode == other.multi_opening_mode
            && self.wall_attrs == other.wall_attrs
            && self.wall_plates == other.wall_plates
            && self.wall_layouts == other.wall_layouts
            && self.stress_cfg == other.stress_cfg
            && self.steel_design_attrs == other.steel_design_attrs
            && self.girder_slabs == other.girder_slabs
            && self.rc_beam_long_shear_cracking == other.rc_beam_long_shear_cracking
            && self.unassigned_beams == other.unassigned_beams
            && self.unassigned_posts == other.unassigned_posts
            && self.axes == other.axes
            && self.member_hysteresis_attrs == other.member_hysteresis_attrs
            && self.member_end_sections == other.member_end_sections
            && self.girder_profiles == other.girder_profiles
            && self.column_bases == other.column_bases
            && self.section_bases == other.section_bases
            && self.member_bases == other.member_bases
            && self.member_splices == other.member_splices
            && self.brace_joints == other.brace_joints
            && self.story_links == other.story_links
            && self.layout_rules == other.layout_rules
            && self.girder_runs == other.girder_runs
            && self.frame_connections == other.frame_connections
            && self.edge_slabs == other.edge_slabs
            && self.beam_layouts == other.beam_layouts
            && self.section_splices == other.section_splices
            && self.rc_member_cutoffs == other.rc_member_cutoffs
            && self.elastic_members == other.elastic_members
            && self.slit_factors == other.slit_factors
            && self.damper_attrs == other.damper_attrs
            && self.damper_defs == other.damper_defs
            && self.girder_torsion == other.girder_torsion
            && self.panel_zone == other.panel_zone
            && self.panel_overrides == other.panel_overrides
            && self.wall_regions == other.wall_regions
            && self.floor_assignment_regions == other.floor_assignment_regions
            && self.wall_assignment_regions == other.wall_assignment_regions
            && self.next_secondary_member_id == other.next_secondary_member_id
    }

    /// 指定部材の先頭のダンパー特性を返す。指定がなければ `None`。
    pub fn damper_props(&self, elem: ElemId) -> Option<DamperProps> {
        self.damper_attrs
            .iter()
            .find(|a| a.elem == elem)
            .map(|a| a.props)
    }

    /// ダンパー要素の特性を設定／解除する。`None` を渡すと指定を解除する。
    /// 戻り値は変更前の指定（undo 用）。
    pub fn set_damper_props(
        &mut self,
        elem: ElemId,
        props: Option<DamperProps>,
    ) -> Option<DamperProps> {
        let old = self.damper_props(elem);
        self.damper_attrs.retain(|a| a.elem != elem);
        if let Some(p) = props {
            self.damper_attrs.push(DamperAttr { elem, props: p });
        }
        old
    }

    /// モデル内の全ての `NodeId` 参照（節点自身の ID を含む）へ `f` を適用する。
    /// 節点の削除・挿入に伴う ID 繰り上げ／繰り下げ（sepika-edit）で用いる。
    ///
    /// **`NodeId` を持つフィールドを `Model` へ追加したら必ずここへ追随すること**
    /// （`validate`・`eq_ignoring_dofmap` と同様）。
    pub fn visit_node_ids(&mut self, mut f: impl FnMut(&mut NodeId)) {
        for plan in &mut self.story_plans {
            for group in plan.groups.iter_mut().flatten() {
                for id in &mut group.nodes {
                    f(id)
                }
            }
        }
        for (node, _) in &mut self.panel_overrides {
            f(node);
        }
        for site in &mut self.foundations.sites {
            f(&mut site.center);
            f(&mut site.support);
        }
        for a in &mut self.weight_settings.assignments {
            if let WeightScope::Node(id) = &mut a.scope {
                f(id);
            }
        }
        for rule in &mut self.layout_rules {
            rule.visit_nodes(&mut f);
        }
        for c in &mut self.frame_connections {
            if let FrameConnection::Attachment { node, .. } = c {
                f(node);
            }
        }
        for node in &mut self.nodes {
            f(&mut node.id);
        }
        for id in &mut self.generated_masters {
            f(id);
        }
        for elem in &mut self.elements {
            for n in &mut elem.nodes {
                f(n);
            }
        }
        for story in &mut self.stories {
            for n in &mut story.node_ids {
                f(n);
            }
        }
        for group in &mut self.axes {
            for axis in &mut group.axes {
                for n in &mut axis.nodes {
                    f(n);
                }
            }
        }
        for region in &mut self.floor_regions {
            for n in &mut region.boundary {
                f(n);
            }
        }
        for region in &mut self.wall_regions {
            for n in &mut region.boundary {
                f(n);
            }
        }
        for c in self.constraints.iter_mut().chain(
            self.seismic_weight_generation
                .iter_mut()
                .flat_map(|record| &mut record.automatic_diaphragms),
        ) {
            match c {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    f(master);
                    for s in slaves {
                        f(s);
                    }
                }
                Constraint::Mpc { master, terms } => {
                    f(master);
                    for (n, _, _) in terms {
                        f(n);
                    }
                }
            }
        }
        if let Some(record) = &mut self.seismic_weight_generation {
            for entry in &mut record.released_nodes {
                f(&mut entry.node);
            }
            for (node, _) in &mut record.automatic_node_stories {
                f(node);
            }
            for (master, _) in &mut record.automatic_master_restraints {
                f(master);
            }
        }
        for lc in &mut self.load_cases {
            for pos in lc.member.iter_mut().flat_map(|l| l.extent.positions_mut()) {
                if let LoadPosition::Node(id) = pos {
                    f(id);
                }
            }
            for nl in &mut lc.nodal {
                f(&mut nl.node);
            }
        }
    }

    /// モデル内の全ての `StoryId` 参照（階自身の ID を含む）へ `f` を適用する
    /// （[`Model::visit_node_ids`] と同じ規約）。
    ///
    /// 階の追加・削除では「ID＝配列位置」の不変条件を保つために ID の繰り上げが
    /// 必要になる。参照箇所を呼び出し側へ散らさないよう、走査はここに集約する。
    pub fn visit_story_ids(&mut self, mut f: impl FnMut(&mut StoryId)) {
        for plan in &mut self.story_plans {
            f(&mut plan.story);
        }
        for a in &mut self.weight_settings.assignments {
            if let WeightScope::Story(story, _) = &mut a.scope {
                f(story);
            }
        }
        for rule in &mut self.girder_profiles {
            f(&mut rule.story);
        }
        let settings = &mut self.stress_cfg.irregularity;
        for wall in &mut settings.walls {
            f(&mut wall.story);
        }
        for (mut story, basis) in std::mem::take(&mut settings.opening_piers) {
            f(&mut story);
            settings.opening_piers.insert(story, basis);
        }
        for interval in &mut self.lumped_skeleton_intervals {
            f(&mut interval.story);
        }
        for slab in &mut self.slabs {
            if let Some(story) = &mut slab.reference_story {
                f(story);
            }
        }
        if let Some(record) = &mut self.seismic_weight_generation {
            for (_, story) in &mut record.automatic_node_stories {
                f(story);
            }
            for (story, _) in &mut record.calculated_weights {
                f(story);
            }
        }
        for story in &mut self.stories {
            f(&mut story.id);
        }
        for node in &mut self.nodes {
            if let Some(sid) = &mut node.story {
                f(sid);
            }
        }
        for load in self.load_cases.iter_mut().flat_map(|case| &mut case.nodal) {
            if let LoadSource::SeismicAi(story) = &mut load.source {
                f(story);
            }
        }
        for c in self.constraints.iter_mut().chain(
            self.seismic_weight_generation
                .iter_mut()
                .flat_map(|record| &mut record.automatic_diaphragms),
        ) {
            if let Constraint::RigidDiaphragm { story, .. } = c {
                f(story);
            }
        }
    }

    /// モデル内の全ての `SectionId` 参照（断面自身の ID を含む）へ `f` を適用する
    /// （[`Model::visit_node_ids`] と同じ規約）。
    pub fn visit_section_ids(&mut self, mut f: impl FnMut(&mut crate::ids::SectionId)) {
        for set in self.floor_load_sets.values_mut() {
            if let Some(id) = &mut set.section {
                f(id);
            }
        }
        for slab in &mut self.edge_slabs {
            f(&mut slab.section);
        }
        for link in &mut self.material_plan.links {
            f(&mut link.section);
        }
        for row in &mut self.section_bases {
            f(&mut row.section);
        }
        for row in &mut self.section_splices {
            f(&mut row.section);
        }
        for sec in &mut self.sections {
            f(&mut sec.id);
        }
        for elem in &mut self.elements {
            if let Some(sid) = &mut elem.section {
                f(sid);
            }
        }
        for attr in &mut self.member_end_sections {
            for id in attr.sections.iter_mut().flatten() {
                f(id);
            }
        }
        for region in &mut self.floor_regions {
            for sm in &mut region.secondary_beams {
                if let Some(sid) = &mut sm.section {
                    f(sid);
                }
            }
        }
        for slab in &mut self.slabs {
            if let Some(sid) = &mut slab.plate.section {
                f(sid);
            }
        }
        for plate in &mut self.wall_plates {
            if let Some(sid) = &mut plate.section {
                f(sid);
            }
        }
        for sm in self
            .unassigned_beams
            .iter_mut()
            .chain(self.unassigned_posts.iter_mut())
        {
            if let Some(sid) = &mut sm.section {
                f(sid);
            }
        }
        for region in &mut self.wall_regions {
            for sm in &mut region.posts {
                if let Some(sid) = &mut sm.section {
                    f(sid);
                }
            }
        }
    }

    /// モデル内の全ての `MaterialId` 参照（材料自身の ID を含む）へ `f` を適用する
    /// （[`Model::visit_node_ids`] と同じ規約）。
    pub fn visit_material_ids(&mut self, mut f: impl FnMut(&mut crate::ids::MaterialId)) {
        for rule in &mut self.material_plan.rules {
            f(&mut rule.material);
        }
        for mat in &mut self.materials {
            f(&mut mat.id);
        }
        for sec in &mut self.sections {
            for mid in [
                &mut sec.material,
                &mut sec.rebar_material,
                &mut sec.shear_rebar_material,
            ]
            .into_iter()
            .flatten()
            {
                f(mid);
            }
        }
    }

    /// モデル内の全ての `ElemId` 参照（要素自身の ID・部材荷重・部材別重量・側テーブル属性・
    /// 二次部材の主架構アンカー）へ `f` を適用する（[`Model::visit_node_ids`] と同じ規約）。
    pub fn visit_elem_ids(&mut self, mut f: impl FnMut(&mut ElemId)) {
        for rule in &mut self.layout_rules {
            if let LayoutRule::Direction {
                reference, target, ..
            } = rule
            {
                f(reference);
                f(target);
            }
        }
        for link in &mut self.story_links {
            f(&mut link.source);
            f(&mut link.target);
        }
        for slab in &mut self.slabs {
            if let SlabDatum::Beam(SupportMemberId::Primary(id)) = &mut slab.plate.datum {
                f(id)
            }
        }
        for layout in &mut self.beam_layouts {
            for edge in &mut layout.boundary {
                if let SupportMemberId::Primary(id) = &mut edge.support {
                    f(id);
                }
            }
            if let BeamDirection::Parallel(SupportMemberId::Primary(id))
            | BeamDirection::Perpendicular(SupportMemberId::Primary(id)) = &mut layout.direction
            {
                f(id);
            }
        }
        for slab in &mut self.edge_slabs {
            f(&mut slab.beam);
            if let EdgePlan::Corner { other, .. } = &mut slab.plan {
                f(other);
            }
        }
        for run in &mut self.girder_runs {
            run.members.iter_mut().for_each(&mut f);
        }
        for c in &mut self.frame_connections {
            match c {
                FrameConnection::Post { member: host, .. }
                | FrameConnection::Attachment { host, .. } => f(host),
                FrameConnection::Crossing { members, .. }
                | FrameConnection::BracePair { members, .. } => members.iter_mut().for_each(&mut f),
            }
        }
        for element in self.stress_cfg.irregularity.reference_columns_mut() {
            f(element);
        }
        for elem in &mut self.elements {
            f(&mut elem.id);
        }
        for lc in &mut self.load_cases {
            for ml in &mut lc.member {
                f(&mut ml.elem);
                for pos in ml.extent.positions_mut() {
                    if let LoadPosition::Member(id) = pos {
                        f(id);
                    }
                }
            }
        }
        self.visit_primary_support_elem_ids(&mut f);
        self.shift_elem_attr_refs(&mut f);
    }

    /// 割当領域の境界と二次部材のアンカーにある主架構部材 ID に `f` を適用する。
    pub fn visit_primary_support_elem_ids(&mut self, mut f: impl FnMut(&mut ElemId)) {
        self.floor_assignment_regions.visit_primary_supports(&mut f);
        self.wall_assignment_regions.visit_primary_supports(&mut f);
        for member in self
            .unassigned_beams
            .iter_mut()
            .chain(self.unassigned_posts.iter_mut())
            .chain(
                self.floor_regions
                    .iter_mut()
                    .flat_map(|r| &mut r.secondary_beams),
            )
            .chain(self.wall_regions.iter_mut().flat_map(|r| &mut r.posts))
        {
            let anchors = match &mut member.ends {
                SecondaryMemberEnds::Supported(anchors) => anchors.as_mut_slice(),
                SecondaryMemberEnds::Cantilever { support, .. } => std::slice::from_mut(support),
                SecondaryMemberEnds::Detached(_) => &mut [],
            };
            for anchor in anchors {
                if let SupportMemberId::Primary(id) = &mut anchor.support {
                    f(id);
                }
            }
        }
    }

    /// 参照先が存在しないか、壁要素でない最初の壁属性を、部材番号付きエラーで返す。
    pub fn validate_wall_attr_refs(&self) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;

        for attr in &self.wall_attrs {
            let id = attr.elem.0;
            match self.element(attr.elem).map(|elem| elem.kind) {
                Some(ElementKind::Wall) => {}
                None => {
                    return Err(CoreError::DanglingRef(format!(
                        "{WALL_ATTR_LABEL} -> 部材 {id}"
                    )))
                }
                Some(_) => {
                    return Err(CoreError::InvalidInput(format!(
                        "{WALL_ATTR_LABEL} -> 部材 {id} は壁要素ではありません"
                    )))
                }
            }
        }
        Ok(())
    }

    /// 参照先が存在しない最初の鉄骨部材の検定属性を、部材番号付きエラーで返す。
    pub fn validate_steel_design_attr_refs(&self) -> Result<(), crate::error::CoreError> {
        for attr in &self.steel_design_attrs {
            if self.element(attr.elem).is_none() {
                return Err(crate::error::CoreError::DanglingRef(format!(
                    "{STEEL_DESIGN_ATTR_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
        }
        Ok(())
    }

    pub fn is_girder(&self, elem: ElemId) -> bool {
        self.element(elem)
            .filter(|e| e.kind == ElementKind::Beam)
            .and_then(|e| self.element_section(e))
            .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Girder))
    }
    pub fn girder_slab(&self, elem: ElemId) -> GirderSlabSetting {
        self.girder_slabs
            .iter()
            .find(|a| a.elem == elem)
            .copied()
            .unwrap_or(GirderSlabSetting {
                elem,
                sides: None,
                bending_factor: None,
                perimeter: PerimeterMode::Auto,
            })
    }
    pub fn slab_attachment(&self, elem: ElemId) -> Option<SlabAttachment> {
        self.girder_slab(elem).sides
    }

    pub fn can_set_rc_beam_long_shear_cracking(&self, elem: ElemId) -> bool {
        self.is_rc_rect_girder(elem)
    }

    /// 指定が普通のRC矩形大梁に適用できるかを返す。
    pub fn is_rc_rect_girder(&self, elem: ElemId) -> bool {
        self.element(elem)
            .filter(|element| element.kind == ElementKind::Beam)
            .and_then(|element| self.element_section(element))
            .is_some_and(|section| {
                section.frame_use == Some(FrameSectionUse::Girder)
                    && matches!(
                        section.shape,
                        Some(crate::section_shape::SectionShape::RcBeamRect { .. })
                    )
            })
    }

    /// 対象のRC梁で長期せん断ひび割れを許容する指定があるかを返す。
    pub fn rc_beam_allows_long_shear_cracking(&self, elem: ElemId) -> bool {
        self.can_set_rc_beam_long_shear_cracking(elem)
            && self
                .rc_beam_long_shear_cracking
                .iter()
                .any(|attr| attr.elem == elem)
    }

    /// 参照先が存在しない、または重複した長期せん断ひび割れ許容指定を報告する。
    pub fn validate_rc_beam_long_shear_cracking_refs(&self) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;
        let mut seen = std::collections::HashSet::new();
        for attr in &self.rc_beam_long_shear_cracking {
            if self.element(attr.elem).is_none() {
                return Err(CoreError::DanglingRef(format!(
                    "{RC_BEAM_LONG_SHEAR_CRACKING_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
            if !seen.insert(attr.elem) {
                return Err(CoreError::DuplicateId(format!(
                    "{RC_BEAM_LONG_SHEAR_CRACKING_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
        }
        Ok(())
    }

    /// 参照先が存在しない最初の履歴則・RC梁基準分布の指定を、部材番号付きエラーで返す。
    pub fn validate_member_hysteresis_attr_refs(&self) -> Result<(), crate::error::CoreError> {
        for attr in &self.member_hysteresis_attrs {
            if self.element(attr.elem).is_none() {
                return Err(crate::error::CoreError::DanglingRef(format!(
                    "{MEMBER_HYSTERESIS_ATTR_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
        }
        Ok(())
    }

    /// 参照先が存在しない最初の制振ダンパー属性を、部材番号付きエラーで返す。
    pub fn validate_damper_attr_refs(&self) -> Result<(), crate::error::CoreError> {
        for attr in &self.damper_attrs {
            if self.element(attr.elem).is_none() {
                return Err(crate::error::CoreError::DanglingRef(format!(
                    "{DAMPER_ATTR_LABEL} -> 部材 {}",
                    attr.elem.0
                )));
            }
        }
        Ok(())
    }

    /// 条件に一致する部材属性・部材別重量指定の参照先と入力種別を返す。
    pub fn find_elem_attr_ref(
        &self,
        mut matches: impl FnMut(ElemId) -> bool,
    ) -> Option<(ElemId, &'static str)> {
        for a in &self.weight_settings.assignments {
            if let Some(SupportMemberId::Primary(id)) = a.scope.target() {
                if matches(id) {
                    return Some((id, "個別重量条件"));
                }
            }
        }
        macro_rules! find {
            (load_cfg) => {
                if let Some(reference) = self.load_cfg.as_ref().and_then(|cfg| cfg.find_member_weight_ref(&mut matches)) {
                    return Some(reference);
                }
            };
            ($($collection:ident).+, $field:ident, $label:expr) => {
                if let Some(entry) = self.$($collection).+.iter().find(|entry| matches(entry.$field)) {
                    return Some((entry.$field, $label));
                }
            };
        }
        for_each_elem_attr_collection!(find);
        None
    }

    /// 要素に紐づく全ての側テーブル属性・部材別重量指定の参照に `f` を適用する。
    /// 要素の追加・削除に伴う ID 繰上げ／繰下げで、参照整合を保つために用いる
    /// （要素自身の ID・部材荷重も含めた全参照は [`Model::visit_elem_ids`]）。
    pub fn shift_elem_attr_refs(&mut self, mut f: impl FnMut(&mut ElemId)) {
        for a in &mut self.weight_settings.assignments {
            if let WeightScope::Member(SupportMemberId::Primary(id)) = &mut a.scope {
                f(id);
            }
        }
        macro_rules! shift {
            (load_cfg) => {
                if let Some(cfg) = &mut self.load_cfg {
                    cfg.visit_member_weight_refs(&mut f);
                }
            };
            ($($collection:ident).+, $field:ident, $label:expr) => {
                for entry in &mut self.$($collection).+ {
                    f(&mut entry.$field);
                }
            };
        }
        for_each_elem_attr_collection!(shift);
    }

    /// 指定要素に紐づく全ての側テーブル属性を取り外して返す（要素削除時の退避用）。
    pub fn take_elem_attrs(&mut self, elem: ElemId) -> ElemAttrs {
        fn take_ordered<T, V>(
            entries: &mut Vec<T>,
            mut removed_value: impl FnMut(&T) -> Option<V>,
        ) -> Vec<(usize, V)> {
            let mut removed = Vec::new();
            let mut index = 0;
            entries.retain(|entry| {
                let value = removed_value(entry);
                let keep = value.is_none();
                if let Some(value) = value {
                    removed.push((index, value));
                }
                index += 1;
                keep
            });
            removed
        }
        let (extra_line_weight, finish_area_weight, damper_weight) = self
            .load_cfg
            .as_mut()
            .map(|cfg| {
                (
                    take_ordered(&mut cfg.extra_line_weight, |&(id, value)| {
                        (id == elem).then_some(value)
                    }),
                    take_ordered(&mut cfg.finish_area_weight, |&(id, value)| {
                        (id == elem).then_some(value)
                    }),
                    take_ordered(&mut cfg.dampers, |damper| {
                        (damper.elem == elem).then_some(damper.total_weight)
                    }),
                )
            })
            .unwrap_or_default();
        ElemAttrs {
            wall: take_ordered(&mut self.wall_attrs, |attr| {
                (attr.elem == elem).then(|| attr.clone())
            }),
            steel_design: take_ordered(&mut self.steel_design_attrs, |attr| {
                (attr.elem == elem).then(|| attr.clone())
            }),
            girder_slabs: take_ordered(&mut self.girder_slabs, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            rc_beam_long_shear_cracking: take_ordered(
                &mut self.rc_beam_long_shear_cracking,
                |attr| (attr.elem == elem).then_some(*attr),
            ),
            hysteresis: take_ordered(&mut self.member_hysteresis_attrs, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            end_sections: take_ordered(&mut self.member_end_sections, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            brace_joints: take_ordered(&mut self.brace_joints, |attr| {
                (attr.elem == elem).then(|| attr.clone())
            }),
            column_bases: take_ordered(&mut self.member_bases, |a| {
                (a.elem == elem).then(|| a.clone())
            }),
            splices: take_ordered(&mut self.member_splices, |attr| {
                (attr.elem == elem).then(|| attr.clone())
            }),
            rc_member_cutoffs: take_ordered(&mut self.rc_member_cutoffs, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            elastic_members: take_ordered(&mut self.elastic_members, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            slit_factors: take_ordered(&mut self.slit_factors, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            damper: take_ordered(&mut self.damper_attrs, |attr| {
                (attr.elem == elem).then_some(*attr)
            }),
            weight_assignments: take_ordered(&mut self.weight_settings.assignments, |a| {
                (a.scope.target() == Some(SupportMemberId::Primary(elem))).then(|| a.clone())
            }),
            extra_line_weight,
            finish_area_weight,
            damper_weight,
        }
    }

    /// 取り外した側テーブル属性を、指定要素 ID へ紐づけ直して復元する
    /// （要素削除の undo 用）。各属性の `elem` は `elem` へ上書きする。
    pub fn restore_elem_attrs(&mut self, elem: ElemId, attrs: ElemAttrs) {
        for (index, mut a) in attrs.weight_assignments {
            if let WeightScope::Member(id) = &mut a.scope {
                *id = SupportMemberId::Primary(elem);
            }
            let entries = &mut self.weight_settings.assignments;
            entries.insert(index.min(entries.len()), a);
        }
        for (index, mut attr) in attrs.wall {
            attr.elem = elem;
            self.wall_attrs
                .insert(index.min(self.wall_attrs.len()), attr);
        }
        for (index, mut attr) in attrs.steel_design {
            attr.elem = elem;
            self.steel_design_attrs
                .insert(index.min(self.steel_design_attrs.len()), attr);
        }
        for (index, mut attr) in attrs.girder_slabs {
            attr.elem = elem;
            let entries = &mut self.girder_slabs;
            entries.insert(index.min(entries.len()), attr);
        }
        for (index, mut attr) in attrs.rc_beam_long_shear_cracking {
            attr.elem = elem;
            let entries = &mut self.rc_beam_long_shear_cracking;
            entries.insert(index.min(entries.len()), attr);
        }
        for (index, mut attr) in attrs.hysteresis {
            attr.elem = elem;
            self.member_hysteresis_attrs
                .insert(index.min(self.member_hysteresis_attrs.len()), attr);
        }
        for (index, mut attr) in attrs.end_sections {
            attr.elem = elem;
            let entries = &mut self.member_end_sections;
            entries.insert(index.min(entries.len()), attr);
        }
        for (index, mut attr) in attrs.brace_joints {
            attr.elem = elem;
            self.brace_joints
                .insert(index.min(self.brace_joints.len()), attr);
        }
        for (index, mut attr) in attrs.column_bases {
            attr.elem = elem;
            self.member_bases
                .insert(index.min(self.member_bases.len()), attr);
        }
        for (index, mut attr) in attrs.splices {
            attr.elem = elem;
            self.member_splices
                .insert(index.min(self.member_splices.len()), attr);
        }
        for (index, mut attr) in attrs.rc_member_cutoffs {
            attr.elem = elem;
            let entries = &mut self.rc_member_cutoffs;
            entries.insert(index.min(entries.len()), attr);
        }
        for (index, mut attr) in attrs.elastic_members {
            attr.elem = elem;
            self.elastic_members
                .insert(index.min(self.elastic_members.len()), attr);
        }
        for (index, mut attr) in attrs.slit_factors {
            attr.elem = elem;
            let entries = &mut self.slit_factors;
            entries.insert(index.min(entries.len()), attr);
        }
        for (index, mut attr) in attrs.damper {
            attr.elem = elem;
            self.damper_attrs
                .insert(index.min(self.damper_attrs.len()), attr);
        }
        if !attrs.extra_line_weight.is_empty()
            || !attrs.finish_area_weight.is_empty()
            || !attrs.damper_weight.is_empty()
        {
            let cfg = self.load_cfg.get_or_insert_with(LoadCfg::default);
            for (index, value) in attrs.extra_line_weight {
                cfg.extra_line_weight
                    .insert(index.min(cfg.extra_line_weight.len()), (elem, value));
            }
            for (index, value) in attrs.finish_area_weight {
                cfg.finish_area_weight
                    .insert(index.min(cfg.finish_area_weight.len()), (elem, value));
            }
            for (index, total_weight) in attrs.damper_weight {
                cfg.dampers.insert(
                    index.min(cfg.dampers.len()),
                    DamperSpec { elem, total_weight },
                );
            }
        }
    }

    /// 部材に保存された履歴則（増分解析用）の指定を返す。
    pub fn member_hysteresis(&self, elem: ElemId) -> Option<HysteresisModel> {
        self.member_hysteresis_attrs
            .iter()
            .find(|a| a.elem == elem)
            .map(|a| a.rule)
    }

    /// 部材に指定された履歴則（時刻歴応答解析用）を返す。
    /// 鋼材端の連成ばねは個別指定を使わず、その他は時刻歴の指定、増分の指定の順で採用する。
    pub fn member_hysteresis_th(&self, elem: ElemId) -> Option<HysteresisModel> {
        if self
            .element(elem)
            .is_some_and(|e| self.uses_steel_nm_end_springs(e))
        {
            return None;
        }
        self.member_hysteresis_attrs
            .iter()
            .find(|a| a.elem == elem)
            .map(|a| a.rule_th.unwrap_or(a.rule))
    }

    /// 部材に指定された時刻歴用スロットの生値を返す。
    pub fn member_hysteresis_th_raw(&self, elem: ElemId) -> Option<HysteresisModel> {
        self.member_hysteresis_attrs
            .iter()
            .find(|a| a.elem == elem)
            .and_then(|a| a.rule_th)
    }

    fn prune_default_hysteresis(&mut self, elem: ElemId) {
        self.member_hysteresis_attrs.retain(|a| {
            !(a.elem == elem
                && a.rule == HysteresisModel::Auto
                && a.rule_th.is_none()
                && a.rc_beam_reference.is_none())
        });
    }

    /// 部材の履歴則（増分解析用）を設定する。`HysteresisModel::Auto` を指定した
    /// 場合は増分用の指定を解除（既定に従う）。時刻歴用スロットは変更しない。
    /// 戻り値は変更前の指定（undo 用）。
    pub fn set_member_hysteresis(
        &mut self,
        elem: ElemId,
        rule: HysteresisModel,
    ) -> Option<HysteresisModel> {
        let old = self.member_hysteresis(elem);
        if let Some(a) = self
            .member_hysteresis_attrs
            .iter_mut()
            .find(|a| a.elem == elem)
        {
            a.rule = rule;
        } else if rule != HysteresisModel::Auto {
            self.member_hysteresis_attrs.push(MemberHysteresisAttr {
                elem,
                rule,
                rule_th: None,
                rc_beam_reference: None,
            });
        }
        self.prune_default_hysteresis(elem);
        old
    }

    /// 部材の履歴則（時刻歴応答解析用スロット）を設定する。`None` は明示指定の解除。
    /// 戻り値は変更前のスロット生値（undo 用）。
    pub fn set_member_hysteresis_th(
        &mut self,
        elem: ElemId,
        rule_th: Option<HysteresisModel>,
    ) -> Option<HysteresisModel> {
        let old = self.member_hysteresis_th_raw(elem);
        if let Some(a) = self
            .member_hysteresis_attrs
            .iter_mut()
            .find(|a| a.elem == elem)
        {
            a.rule_th = rule_th;
        } else if rule_th.is_some() {
            self.member_hysteresis_attrs.push(MemberHysteresisAttr {
                elem,
                rule: HysteresisModel::Auto,
                rule_th,
                rc_beam_reference: None,
            });
        }
        self.prune_default_hysteresis(elem);
        old
    }

    /// 方式を省略した矩形RC大梁は材端別基準とし、スラブ定着筋量は未確認とする。
    pub fn resolved_rc_beam_reference(&self, elem: ElemId) -> Option<RcBeamReference> {
        self.member_rc_beam_reference(elem).or_else(|| {
            (self.element(elem)?.force_regime == ForceRegime::ByRole
                && self.is_rc_rect_girder(elem))
            .then_some(RcBeamReference::DirectionalHalfSpan {
                slab_tension_area_mm2: [None; 2],
            })
        })
    }

    /// RC梁基準の明示指定だけを返す。
    pub fn member_rc_beam_reference(&self, elem: ElemId) -> Option<RcBeamReference> {
        self.member_hysteresis_attrs
            .iter()
            .find(|a| a.elem == elem)
            .and_then(|a| a.rc_beam_reference)
    }

    /// RC梁の基準分布を明示する。履歴則の増分・時刻歴スロットは保持する。
    pub fn set_member_rc_beam_reference(
        &mut self,
        elem: ElemId,
        reference: Option<RcBeamReference>,
    ) -> Option<RcBeamReference> {
        let old = self.member_rc_beam_reference(elem);
        if let Some(a) = self
            .member_hysteresis_attrs
            .iter_mut()
            .find(|a| a.elem == elem)
        {
            a.rc_beam_reference = reference;
        } else if reference.is_some() {
            self.member_hysteresis_attrs.push(MemberHysteresisAttr {
                elem,
                rule: HysteresisModel::Auto,
                rule_th: None,
                rc_beam_reference: reference,
            });
        }
        self.prune_default_hysteresis(elem);
        old
    }

    /// 標準荷重ケース一式（DL・LL(架構用)・LL(地震用)・EX・EY）と標準荷重組合せ
    /// （長期 DL+LL、短期地震 DL+LL±EX・DL+LL±EY）を持つ空モデルを作る
    /// （新規作成の既定。[`default_load_cases`]・[`default_combinations`] 参照）。
    pub fn with_default_load_cases() -> Self {
        Model {
            load_cases: default_load_cases(),
            combinations: default_combinations(),
            ..Model::default()
        }
    }

    /// 解析で参照する RC 専用形状の適用条件を検証する。
    pub fn validate_rc_section_usage(&self) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;
        for section in &self.sections {
            section
                .validate_rc_frame_use()
                .map_err(CoreError::InvalidInput)?;
        }
        for element in &self.elements {
            if let Some(section) = self.element_section(element) {
                section
                    .validate_rc_element_use(element.kind)
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!("ElemId({}): {reason}", element.id.0))
                    })?;
            }
        }
        for member in self.beams().chain(self.posts()) {
            if let Some(section) = member.section.and_then(|id| self.section(id)) {
                section
                    .validate_rc_secondary_use(member.kind)
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!(
                            "SecondaryMemberId({}) {:?}: {reason}",
                            member.id.0, member.kind
                        ))
                    })?;
            }
        }
        for (id, section) in self
            .slabs
            .iter()
            .map(|s| (format!("SlabId({})", s.id.0), s.section()))
            .chain(
                self.wall_plates
                    .iter()
                    .map(|w| (format!("WallPlateId({})", w.id.0), w.section)),
            )
        {
            if let Some(section) = section.and_then(|id| self.section(id)) {
                section
                    .validate_rc_plate_use()
                    .map_err(|reason| CoreError::InvalidInput(format!("{id}: {reason}")))?;
            }
        }
        Ok(())
    }

    /// 登録断面の用途と、各割当先の参照・用途一致を検証する。断面の未割当は許容する。
    pub fn validate_section_uses(&self) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;
        self.validate_member_end_section_ids()?;
        let assigned = |id| {
            self.section(id).ok_or_else(|| {
                CoreError::DanglingRef(format!("SectionId({}): 断面がありません", id.0))
            })
        };
        for section in &self.sections {
            section.registered_use().map_err(CoreError::InvalidInput)?;
        }
        for element in &self.elements {
            self.validate_element_section_usage(element)?;
        }
        self.validate_secondary_section_usage()?;
        for slab in &self.slabs {
            if let Some(id) = slab.plate.section {
                assigned(id)?
                    .require_use(FrameSectionUse::Slab)
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!("SlabId({}): {reason}", slab.id.0))
                    })?;
            }
        }
        for plate in &self.wall_plates {
            if let Some(id) = plate.section {
                assigned(id)?
                    .require_use(FrameSectionUse::Wall)
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!("WallPlateId({}): {reason}", plate.id.0))
                    })?;
            }
        }
        Ok(())
    }

    /// 割当済みの部材の断面参照と用途を検証する。未割当は許容する。
    pub fn validate_element_section_usage(
        &self,
        element: &ElementData,
    ) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;
        self.check_member_end_sections(element, self.member_end_sections(element.id), None)?;
        if let Some(lengths) = self.rc_member_cutoff(element.id) {
            Self::check_rc_cutoff(element, self.element_section(element), lengths)?;
        }
        let Some(id) = element.section else {
            return Ok(());
        };
        let section = self.section(id).ok_or_else(|| {
            CoreError::DanglingRef(format!(
                "ElemId({}) -> SectionId({}): 断面がありません",
                element.id.0, id.0
            ))
        })?;
        section
            .validate_element_use(element.kind)
            .map_err(|reason| {
                CoreError::InvalidInput(format!("ElemId({}): {reason}", element.id.0))
            })
    }

    /// 登録断面の更新候補を検証する。割当中の断面の用途は変更できない。
    pub fn validate_section_update(&self, section: &Section) -> Result<(), String> {
        for attr in &self.rc_member_cutoffs {
            if let Some(elem) = self
                .element(attr.elem)
                .filter(|e| e.section == Some(section.id))
            {
                Self::check_rc_cutoff(elem, Some(section), attr.lengths_mm)
                    .map_err(|error| error.to_string())?;
            }
        }
        for attr in &self.member_end_sections {
            if let Some(elem) = self.element(attr.elem) {
                if elem.section == Some(section.id) || attr.sections.contains(&Some(section.id)) {
                    self.check_member_end_sections(elem, attr.sections, Some(section))
                        .map_err(|error| error.to_string())?;
                }
            }
        }
        if section.frame_use.is_none() {
            return section.registered_use().map(|_| ());
        }
        if self
            .section(section.id)
            .is_some_and(|old| old.frame_use != section.frame_use)
            && (self.elements.iter().any(|e| e.section == Some(section.id))
                || self
                    .beams()
                    .chain(self.posts())
                    .any(|m| m.section == Some(section.id))
                || self.slabs.iter().any(|s| s.section() == Some(section.id))
                || self
                    .wall_plates
                    .iter()
                    .any(|p| p.section == Some(section.id)))
        {
            return Err(format!(
                "SectionId({}): 割当中の断面の用途は変更できません",
                section.id.0
            ));
        }
        for element in self
            .elements
            .iter()
            .filter(|e| e.section == Some(section.id))
        {
            section
                .validate_element_use(element.kind)
                .map_err(|reason| format!("ElemId({}): {reason}", element.id.0))?;
        }
        for sm in self
            .beams()
            .chain(self.posts())
            .filter(|sm| sm.section == Some(section.id))
        {
            section
                .require_use(sm.kind.section_use())
                .map_err(|reason| {
                    format!("SecondaryMemberId({}) {:?}: {reason}", sm.id.0, sm.kind)
                })?;
        }
        for slab in self
            .slabs
            .iter()
            .filter(|slab| slab.plate.section == Some(section.id))
        {
            section
                .require_use(FrameSectionUse::Slab)
                .map_err(|reason| format!("SlabId({}): {reason}", slab.id.0))?;
        }
        for plate in self
            .wall_plates
            .iter()
            .filter(|plate| plate.section == Some(section.id))
        {
            section
                .require_use(FrameSectionUse::Wall)
                .map_err(|reason| format!("WallPlateId({}): {reason}", plate.id.0))?;
        }
        section.registered_use().map(|_| ())
    }

    /// 領域内・未割当の全小梁・間柱の断面用途を検証する。
    /// 未割当は許容し、存在しない参照は拒否する。
    pub fn validate_secondary_section_usage(&self) -> Result<(), crate::error::CoreError> {
        for (sm, expected) in self
            .beams()
            .map(|sm| (sm, SecondaryMemberKind::Beam))
            .chain(self.posts().map(|sm| (sm, SecondaryMemberKind::Post)))
        {
            if sm.kind != expected {
                return Err(crate::error::CoreError::InvalidInput(format!(
                    "SecondaryMemberId({}): 種別「{}」が格納先「{}」と一致しません",
                    sm.id.0,
                    sm.kind.section_use().label(),
                    expected.section_use().label()
                )));
            }
            if let Some(id) = sm.section {
                let section = self.section(id).ok_or_else(|| {
                    crate::error::CoreError::DanglingRef(format!(
                        "SecondaryMemberId({}) -> SectionId({})",
                        sm.id.0, id.0
                    ))
                })?;
                Self::validate_secondary_section_use(sm, section)?;
            }
        }
        Ok(())
    }

    /// 二次部材の断面用途が不正な場合、部材 ID・種別・断面 ID と理由を返す。
    pub fn validate_secondary_section_use(
        sm: &SecondaryMember,
        section: &Section,
    ) -> Result<(), crate::error::CoreError> {
        section
            .validate_rc_secondary_use(sm.kind)
            .map_err(|reason| {
                crate::error::CoreError::InvalidInput(format!(
                    "SecondaryMemberId({}) {:?}: {reason}",
                    sm.id.0, sm.kind
                ))
            })?;
        section
            .require_use(sm.kind.section_use())
            .map_err(|reason| {
                crate::error::CoreError::InvalidInput(format!(
                    "SecondaryMemberId({}): {reason}",
                    sm.id.0
                ))
            })?;
        Ok(())
    }

    /// 二次部材 1 件の断面参照と用途を検証する。
    pub fn validate_secondary_member(
        sm: &SecondaryMember,
        label: &str,
        sections: &[Section],
    ) -> Result<(), crate::error::CoreError> {
        use crate::error::CoreError;
        if let Some(sid) = sm.section {
            if sid.index() >= sections.len() || sections[sid.index()].id != sid {
                return Err(CoreError::DanglingRef(format!(
                    "{label} -> Section {}",
                    sid.0
                )));
            }
            Self::validate_secondary_section_use(sm, &sections[sid.index()])?;
        }
        Ok(())
    }

    /// 全小梁（床領域内 + 未割当）を走査する。
    pub fn beams(&self) -> impl Iterator<Item = &SecondaryMember> {
        self.unassigned_beams.iter().chain(
            self.floor_regions
                .iter()
                .flat_map(|r| r.secondary_beams.iter()),
        )
    }

    /// 全間柱（壁領域内 + 未割当）を走査する。
    pub fn posts(&self) -> impl Iterator<Item = &SecondaryMember> {
        self.unassigned_posts
            .iter()
            .chain(self.wall_regions.iter().flat_map(|r| r.posts.iter()))
    }

    /// モデル内の全ての `SlabId` 参照（床板自身の ID・床領域の `slab_ids`）へ
    /// `f` を適用する（[`Model::visit_node_ids`] と同じ規約）。
    ///
    /// **`SlabId` を持つフィールドを `Model` へ追加したら必ずここへ追随すること**。
    pub fn visit_slab_ids(&mut self, mut f: impl FnMut(&mut SlabId)) {
        for slab in &mut self.slabs {
            f(&mut slab.id);
        }
        for region in &mut self.floor_regions {
            for sid in &mut region.slab_ids {
                f(sid);
            }
        }
        for region in &mut self.floor_assignment_regions.regions {
            if let crate::model::PlateAssignment::Plate(id) = &mut region.assignment {
                f(id);
            }
        }
    }

    /// モデル内の全ての `WallPlateId` 参照（壁版自身の ID・壁領域の `wall_plate_ids`）へ
    /// `f` を適用する（[`Model::visit_slab_ids`] と同じ規約の壁側版）。
    ///
    /// **`WallPlateId` を持つフィールドを `Model` へ追加したら必ずここへ追随すること**。
    pub fn visit_wall_plate_ids(&mut self, mut f: impl FnMut(&mut WallPlateId)) {
        for row in &mut self.wall_layouts {
            f(&mut row.id);
        }
        for plate in &mut self.wall_plates {
            f(&mut plate.id);
        }
        for region in &mut self.wall_regions {
            for pid in &mut region.wall_plate_ids {
                f(pid);
            }
        }
        for region in &mut self.wall_assignment_regions.regions {
            if let crate::model::PlateAssignment::Plate(id) = &mut region.assignment {
                f(id);
            }
        }
    }

    /// `keep` が `false` を返す床板を取り除き、`id == index` の不変条件を
    /// 復元したうえで、`FloorRegion.slab_ids` の参照を新しい ID へ張り替える
    /// （取り除かれた床板への参照は削除する）。
    ///
    /// 床板をまとめて間引く処理は必ずこれを通すこと。
    pub fn retain_slabs(&mut self, mut keep: impl FnMut(&Slab) -> bool) {
        let mut remap: Vec<Option<SlabId>> = Vec::with_capacity(self.slabs.len());
        let mut next = 0u32;
        for slab in &self.slabs {
            if keep(slab) {
                remap.push(Some(SlabId(next)));
                next += 1;
            } else {
                remap.push(None);
            }
        }
        if remap.iter().all(|r| r.is_some()) {
            return;
        }

        let mut i = 0usize;
        self.slabs.retain(|_| {
            let k = remap[i].is_some();
            i += 1;
            k
        });
        for (i, slab) in self.slabs.iter_mut().enumerate() {
            slab.id = SlabId(i as u32);
        }

        for region in &mut self.floor_regions {
            region
                .slab_ids
                .retain_mut(|id| match remap.get(id.index()).copied().flatten() {
                    Some(new_id) => {
                        *id = new_id;
                        true
                    }
                    None => false,
                });
        }
        for region in &mut self.floor_assignment_regions.regions {
            if let crate::model::PlateAssignment::Plate(id) = region.assignment {
                region.assignment = match remap.get(id.index()).copied().flatten() {
                    Some(new_id) => crate::model::PlateAssignment::Plate(new_id),
                    None => crate::model::PlateAssignment::Unset,
                };
            }
        }
    }

    /// `keep` が `false` を返す壁版を取り除き、`id == index` の不変条件を
    /// 復元したうえで、`WallRegion.wall_plate_ids` と壁版割当領域の参照を
    /// 新しい ID へ張り替える（取り除かれた壁版への参照は削除・未設定化する）。
    ///
    /// 壁版をまとめて間引く処理は必ずこれを通すこと（[`Model::retain_slabs`] の壁側版）。
    pub fn retain_wall_plates(&mut self, mut keep: impl FnMut(&WallPlate) -> bool) {
        let mut remap: Vec<Option<WallPlateId>> = Vec::with_capacity(self.wall_plates.len());
        let mut next = 0u32;
        for plate in &self.wall_plates {
            if keep(plate) {
                remap.push(Some(WallPlateId(next)));
                next += 1;
            } else {
                remap.push(None);
            }
        }
        if remap.iter().all(|r| r.is_some()) {
            return;
        }

        let mut i = 0usize;
        self.wall_layouts.retain_mut(|row| {
            if let Some(id) = remap.get(row.id.index()).copied().flatten() {
                row.id = id;
                true
            } else {
                false
            }
        });
        self.wall_plates.retain(|_| {
            let k = remap[i].is_some();
            i += 1;
            k
        });
        for (i, plate) in self.wall_plates.iter_mut().enumerate() {
            plate.id = WallPlateId(i as u32);
        }

        for region in &mut self.wall_regions {
            region
                .wall_plate_ids
                .retain_mut(|id| match remap.get(id.index()).copied().flatten() {
                    Some(new_id) => {
                        *id = new_id;
                        true
                    }
                    None => false,
                });
        }
        for region in &mut self.wall_assignment_regions.regions {
            if let crate::model::PlateAssignment::Plate(id) = region.assignment {
                region.assignment = match remap.get(id.index()).copied().flatten() {
                    Some(new_id) => crate::model::PlateAssignment::Plate(new_id),
                    None => crate::model::PlateAssignment::Unset,
                };
            }
        }
    }
}

/// 地震用重量の依存入力と生成結果の一致を確認する記録。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SeismicWeightGeneration {
    pub input_key: Vec<u8>,
    pub output_key: Vec<u8>,
    /// 階 ID と自動算定重量 `[N]`。採用重量の手入力とは別に保持する。
    pub calculated_weights: Vec<(StoryId, f64)>,
    #[serde(default)]
    pub released_nodes: Vec<ReleasedNodeWeight>,
    #[serde(default)]
    pub automatic_diaphragms: Vec<Constraint>,
    /// 自動所属の反映記録。変更された明示所属と区別する。
    pub automatic_node_stories: Vec<(NodeId, StoryId)>,
    #[serde(default)]
    pub automatic_master_restraints: Vec<(NodeId, crate::dof::Dof6Mask)>,
}

impl SeismicWeightGeneration {
    /// 削除された節点を含む生成由来を除外し、再採番後の別節点との誤照合を防ぐ。
    pub fn retain_node_references(&mut self, mut keep: impl FnMut(NodeId) -> bool) {
        self.released_nodes.retain(|e| keep(e.node));
        self.automatic_node_stories.retain(|(node, _)| keep(*node));
        self.automatic_diaphragms
            .retain(|constraint| match constraint {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    keep(*master) && slaves.iter().copied().all(&mut keep)
                }
                Constraint::Mpc { master, terms } => {
                    keep(*master) && terms.iter().all(|(node, _, _)| keep(*node))
                }
            });
        self.automatic_master_restraints
            .retain(|(master, _)| keep(*master));
    }

    /// 自動生成の剛床設定が利用者に変更されていないかを確認する。
    pub fn is_automatic_diaphragm(&self, constraint: &Constraint) -> bool {
        matches!(constraint, Constraint::RigidDiaphragm { .. })
            && self.automatic_diaphragms.contains(constraint)
    }
}

impl Model {
    /// 生成記録と一致する未編集のマスター拘束を識別する。
    pub fn is_automatic_seismic_master_restraint(&self, master: NodeId) -> bool {
        if let Some(record) = &self.seismic_weight_generation {
            return self.nodes.get(master.index()).is_some_and(|node| {
                record
                    .automatic_master_restraints
                    .contains(&(master, node.restraint))
            });
        }
        self.generated_masters.contains(&master)
            && self.constraints.iter().any(|constraint| {
                matches!(constraint, Constraint::RigidDiaphragm { master: id, .. } if *id == master)
                    && self.is_automatic_seismic_diaphragm(constraint)
            })
    }

    /// 記録済み自動剛床、または未記録の全床自動剛床を識別する。
    pub fn is_automatic_seismic_diaphragm(&self, constraint: &Constraint) -> bool {
        if let Some(record) = &self.seismic_weight_generation {
            return record.is_automatic_diaphragm(constraint);
        }
        let Constraint::RigidDiaphragm {
            story,
            master,
            slaves,
            ci_override,
            ..
        } = constraint
        else {
            return false;
        };
        ci_override.is_none()
            && self.generated_masters.contains(master)
            && self.stories.get(story.index()).is_some_and(|s| {
                let floor_nodes: Vec<_> = s
                    .node_ids
                    .iter()
                    .copied()
                    .filter(|id| {
                        self.nodes.get(id.index()).is_some_and(|node| {
                            s.sl_mm().is_some_and(|sl| {
                                (node.coord[2] - sl).abs() <= DIAPHRAGM_LEVEL_TOL_MM
                            })
                        })
                    })
                    .collect();
                floor_nodes == *slaves
            })
    }
}

impl Model {
    pub fn panel_mode(&self, node: NodeId) -> PanelZoneMode {
        self.panel_overrides
            .iter()
            .find(|(n, _)| *n == node)
            .map_or(self.panel_zone, |v| v.1)
    }
    pub fn panels_enabled(&self) -> bool {
        self.panel_zone.is_enabled()
            || self
                .panel_overrides
                .iter()
                .any(|(_, mode)| mode.is_enabled())
    }
    pub fn validate_panel_overrides(&self) -> Result<(), String> {
        let mut seen = std::collections::HashSet::new();
        for &(id, _) in &self.panel_overrides {
            if !seen.insert(id) || self.node(id).is_none() || self.generated_masters.contains(&id) {
                return Err(format!(
                    "節点 N{} の仕口パネル個別指定が重複または不正です",
                    id.0
                ));
            }
        }
        Ok(())
    }

    /// 解析用の剛域。全体OFFでは剛域長だけを抑止し、入力値・フェース・仕口偏心を保持する。
    pub fn analysis_rigid_zone(&self, element: &ElementData) -> RigidZone {
        let mut zone = element.rigid_zone;
        if !self.stress_cfg.consider_rigid_zones {
            zone.local_z_mm = None;
            zone.local_z_source = None;
            zone.source_i = ZoneSource::Auto;
            zone.source_j = ZoneSource::Auto;
            zone.length_i = 0.0;
            zone.length_j = 0.0;
        }
        zone
    }
}
