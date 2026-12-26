//! 応力解析の計算条件の型。
//!
//! - [`StressAnalysisCfg`] — 長期応力解析の計算条件（令82条）。

/// RC矩形柱・梁の雑壁による面内曲げ剛性の算定方式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MiscWallBending {
    #[default]
    Composite,
    OriginalDepth,
}

impl MiscWallBending {
    pub fn label(self) -> &'static str {
        match self {
            Self::Composite => "合成断面の図心回り",
            Self::OriginalDepth => "原断面と同じせいの等面積矩形",
        }
    }
}

/// RC矩形柱・梁の弾性せん断剛性に用いる面積の算定方式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcFrameShearArea {
    #[default]
    StrainEnergy,
    BareRectangle,
}

impl RcFrameShearArea {
    pub fn label(self) -> &'static str {
        match self {
            Self::StrainEnergy => "雑壁込みのひずみエネルギー法",
            Self::BareRectangle => "原断面のみ（κ＝1.5）",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SlitStiffness {
    #[default]
    Jsca,
    WeightOnly,
}

impl SlitStiffness {
    pub fn weight_only(self, slit: super::WallSlit) -> bool {
        self == Self::WeightOnly && (slit.column_face == [true; 2] || slit.both_beam_faces())
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Jsca => "梁はJSCA式・部材別指定優先",
            Self::WeightOnly => "重量のみ",
        }
    }
}

/// 完全スリット付き雑壁を持つ部材の局所 y・z 変位方向別の `[EI倍率, GA倍率]`。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlitFactors {
    pub elem: crate::ids::ElemId,
    pub planes: [Option<[f64; 2]>; 2],
}

impl super::Model {
    pub fn slit_factors(&self, elem: crate::ids::ElemId) -> [Option<[f64; 2]>; 2] {
        self.slit_factors
            .iter()
            .find(|a| a.elem == elem)
            .map_or([None; 2], |a| a.planes)
    }

    pub fn set_slit_factors(&mut self, elem: crate::ids::ElemId, planes: [Option<[f64; 2]>; 2]) {
        self.slit_factors.retain(|a| a.elem != elem);
        if planes != [None; 2] {
            self.slit_factors.push(SlitFactors { elem, planes });
            self.slit_factors.sort_by_key(|a| a.elem);
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RcFrameStiffness {
    #[serde(default)]
    pub slit: SlitStiffness,
    pub bending: MiscWallBending,
    pub shear: RcFrameShearArea,
    /// RC柱の軸剛性に限り袖壁を除く。既定は算入。
    #[serde(default)]
    pub exclude_wings_from_column_area: bool,
}

impl RcFrameStiffness {
    pub fn column_area_label(self) -> &'static str {
        if self.exclude_wings_from_column_area {
            "袖壁を除く"
        } else {
            "袖壁を含む"
        }
    }
}

/// 鋼部材と接合部パネルの同一荷重状態での二方向せん断の合成方法。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SteelShearCombination {
    #[default]
    Vector,
    AbsoluteSum,
}

impl SteelShearCombination {
    pub fn label(self) -> &'static str {
        match self {
            Self::Vector => "ベクトル和（二乗和平方根）",
            Self::AbsoluteSum => "絶対値和",
        }
    }
}

/// 角形鋼管の許容応力度検定で各方向に用いる二面の範囲。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum BoxShearArea {
    #[default]
    Straight,
    Clear,
}

/// 建物共通の耐震壁の面内有効せん断断面積の算定方式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum WallShearAreaMethod {
    #[default]
    StrainEnergy,
    RectangularPlate,
}

impl WallShearAreaMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::StrainEnergy => "側柱込みのひずみエネルギー法",
            Self::RectangularPlate => "壁板のみ（矩形・κ＝1.2）",
        }
    }
}

/// 建物共通のRC壁終局せん断耐力の算定方式。既定は荒川mean。
#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    serde::Serialize,
    serde::Deserialize,
)]
pub enum RcWallShearMethod {
    ArakawaMin,
    #[default]
    ArakawaMean,
}

impl RcWallShearMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::ArakawaMin => "荒川min",
            Self::ArakawaMean => "荒川mean",
        }
    }
}

/// 解析前に設計者が脆性破壊の根拠と対象層（下から0始まり）を指定したRC梁・柱。
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RcBrittleMember {
    pub elem: crate::ids::ElemId,
    pub layer: usize,
    pub basis: String,
}

/// 同じ加力軸・符号についての指定と、先行破壊の見落としがないことの確認根拠。
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RcBrittleSelection {
    pub members: Vec<RcBrittleMember>,
    pub coverage: String,
}

/// RC柱の部材種別に用いる開口と断面せいの組合せ。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcColumnRankMethod {
    #[default]
    ColumnSide,
    OpeningEnvelope,
}

impl RcColumnRankMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::ColumnSide => "柱際開口・圧縮側袖壁込み",
            Self::OpeningEnvelope => "包絡開口・柱本体のみ",
        }
    }
}

/// 袖壁付き柱の部材種別に使う平均せん断応力度。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcWingShearMethod {
    #[default]
    GrossArea,
    Amplified,
}

impl RcWingShearMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::GrossArea => "Q/ΣA",
            Self::Amplified => "1.2Q/ΣA（照合用）",
        }
    }
}

/// 矩形RC柱の終局せん断耐力と設計用せん断力。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcColumnShearMethod {
    #[default]
    Evaluation,
    PrimaryYield,
}
impl RcColumnShearMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::Evaluation => "評価時のM/Q・断面軸力、袖壁は付1.3-42",
            Self::PrimaryYield => "一次M/Q・降伏時軸力、n|Q|（照合用）",
        }
    }
}

/// 長期応力解析の計算条件（令82条の応力解析）。
///
/// 計算条件の指定により、一部の部材（ブレース・柱・制振間柱）について
/// 長期軸力を負担させないことが可能である。
///
/// 制振間柱（damper-equipped mullion column）は本リポジトリに要素種別が未実装のため、
/// 対象外（既知の制約）。ブレースと柱（鉛直部材）のみ対応する。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StressAnalysisCfg {
    #[serde(default)]
    pub rc_column_rank_method: RcColumnRankMethod,
    #[serde(default)]
    pub rc_wing_shear_method: RcWingShearMethod,
    #[serde(default)]
    pub rc_column_shear_method: RcColumnShearMethod,
    #[serde(default)]
    pub irregularity: IrregularitySettings,
    #[serde(default)]
    pub rc_frame_stiffness: RcFrameStiffness,
    /// X正・X負・Y正・Y負の順。空の方向ではRC梁・柱の脆性破壊を自動判定しない。
    #[serde(default)]
    pub rc_brittle: Box<[RcBrittleSelection; 4]>,
    /// RC壁の終局せん断耐力に用いる建物共通の方式。
    pub rc_wall_shear_method: RcWallShearMethod,
    /// 耐震壁の面内初期剛性に用いる断面。既定は側柱込みのひずみエネルギー法。
    #[serde(default)]
    pub wall_shear_area_method: WallShearAreaMethod,
    #[serde(default)]
    pub box_shear_area: BoxShearArea,
    #[serde(default)]
    pub steel_shear_combination: SteelShearCombination,
    /// 長期応力解析でブレース（`ElementKind::Brace`）に軸力を負担させない。
    pub no_long_axial_brace: bool,
    /// 長期応力解析で柱（鉛直な `ElementKind::Beam`）に軸力を負担させない。
    pub no_long_axial_column: bool,
    /// 剛域の算定で、部材フェース・部材せいに取り付く壁を考慮するか（技術基準
    /// 「剛域の計算」。既定は考慮する）。
    ///
    /// `true`（既定）: 柱には袖壁、梁には腰壁・垂壁を含めた寸法で算定する。
    /// 対象は現場打ちコンクリート壁で厚さ 100 mm 以上のもの（耐震壁・雑壁を問わない）。
    /// `false`: 部材の原断面だけで算定する。
    #[serde(default = "default_rigid_zone_consider_walls")]
    pub rigid_zone_consider_walls: bool,
    /// 部材の剛域長を剛性・荷重応答へ反映する。既定true。仕口パネルの偏心は保持する。
    #[serde(default = "default_rigid_zone_consider_walls")]
    pub consider_rigid_zones: bool,
    /// 弾性解析の大梁の部材荷重を剛域で分割せず実材軸全長で換算する。既定は分割。
    #[serde(default)]
    pub full_span_girder_loads: bool,
}

fn default_rigid_zone_consider_walls() -> bool {
    true
}

impl Default for StressAnalysisCfg {
    fn default() -> Self {
        StressAnalysisCfg {
            rc_column_rank_method: RcColumnRankMethod::default(),
            rc_wing_shear_method: RcWingShearMethod::default(),
            rc_column_shear_method: RcColumnShearMethod::default(),
            irregularity: Default::default(),
            rc_frame_stiffness: Default::default(),
            rc_brittle: Default::default(),
            rc_wall_shear_method: RcWallShearMethod::default(),
            wall_shear_area_method: WallShearAreaMethod::default(),
            box_shear_area: Default::default(),
            steel_shear_combination: Default::default(),
            no_long_axial_brace: false,
            no_long_axial_column: false,
            rigid_zone_consider_walls: default_rigid_zone_consider_walls(),
            consider_rigid_zones: true,
            full_span_girder_loads: false,
        }
    }
}

#[cfg(test)]
#[allow(clippy::items_after_test_module)]
mod rigid_zone_switch_tests {
    use super::*;

    #[test]
    fn rigid_zone_switch_defaults_on_and_roundtrips_off() {
        let mut cfg = StressAnalysisCfg::default();
        assert!(cfg.consider_rigid_zones);
        let mut value = serde_json::to_value(&cfg).unwrap();
        value
            .as_object_mut()
            .unwrap()
            .remove("consider_rigid_zones");
        assert!(
            serde_json::from_value::<StressAnalysisCfg>(value)
                .unwrap()
                .consider_rigid_zones
        );
        cfg.consider_rigid_zones = false;
        let restored: StressAnalysisCfg =
            serde_json::from_str(&serde_json::to_string(&cfg).unwrap()).unwrap();
        assert!(!restored.consider_rigid_zones);
        assert!(restored.rigid_zone_consider_walls);
    }
}

/// 層指標専用の条件。既定は並進解析・Ai合力・雑壁考慮と無視の不利側。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IrregularitySettings {
    pub ordinary_eccentricity: bool,
    pub gravity_center: GravityCenter,
    pub mean_column_drift: bool,
    pub use_added_only: bool,
    pub walls: Vec<AdditionalWall>,
    /// 上端階ごとの方立て壁の加算条件。未指定の層は認識だけを行う。
    #[serde(default)]
    pub opening_piers: std::collections::BTreeMap<crate::ids::StoryId, WallStiffnessBasis>,
}

impl IrregularitySettings {
    pub fn reference_columns_mut(&mut self) -> impl Iterator<Item = &mut crate::ids::ElemId> {
        self.opening_piers
            .values_mut()
            .chain(self.walls.iter_mut().map(|w| &mut w.stiffness))
            .filter_map(|basis| match basis {
                WallStiffnessBasis::Column { element, .. } if element.0 != u32::MAX => {
                    Some(element)
                }
                _ => None,
            })
    }
}

/// 層上端階と全体座標で指定する雑壁の有効区間。重量や解析要素は追加しない。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AdditionalWall {
    pub story: crate::ids::StoryId,
    pub start_mm: [f64; 2],
    pub end_mm: [f64; 2],
    pub thickness_mm: f64,
    pub stiffness: WallStiffnessBasis,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum WallStiffnessBasis {
    /// 指定層を下端で横切る基準柱、倍率は1以上。
    Column {
        element: crate::ids::ElemId,
        factor: f64,
    },
    /// 単位壁断面積当たりの水平剛性 [N/mm³]。
    UnitArea { n_per_mm3: f64 },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum GravityCenter {
    #[default]
    AiResultant,
    Columns,
    ColumnsAndWalls,
}

impl GravityCenter {
    pub fn label(self) -> &'static str {
        match self {
            Self::AiResultant => "Ai地震層せん断力の合力位置",
            Self::Columns => "長期柱軸力",
            Self::ColumnsAndWalls => "長期柱軸力と耐震壁軸力",
        }
    }
}
