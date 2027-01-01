//! 部材の履歴則（復元力特性）の型。
//!
//! - [`HysteresisModel`] — 履歴則の種別（武田型・標準型等）。
//! - [`default_member_hysteresis`] — 構造種別ごとの既定履歴則。
//! - [`MemberHysteresisAttr`] — 部材個別の履歴則指定。

use super::*;

/// 増分解析と非線形時刻歴の鋼材端 N–M 連成ばねの表示名。
pub const STEEL_NM_END_SPRING_LABEL: &str = "完全弾塑性 N–M 連成（降伏後剛性 0%）";

pub const RC_COLUMN_SPRING_LABEL: &str = "RC柱 主筋初降伏（軸力・二軸曲げ連成）";
impl Model {
    /// 矩形RC柱の断面解析による材端集中ばね。増分解析のみ。
    pub fn uses_rc_column_springs(&self, elem: &ElementData, kind: AnalysisKind) -> bool {
        kind == AnalysisKind::Incremental
            && elem.kind == ElementKind::Beam
            && self.member_force_regime(elem) == ForceRegime::ConcentratedSpring
            && self.element_section(elem).is_some_and(|s| {
                s.frame_use == Some(FrameSectionUse::Column)
                    && matches!(
                        s.shape,
                        Some(crate::section_shape::SectionShape::RcColumnRect { .. })
                    )
            })
    }

    /// 断面・材料と指定方式が、増分解析と非線形時刻歴の鋼材端 N–M 連成ばねの対象かを返す。
    pub fn uses_steel_nm_end_springs(&self, elem: &ElementData) -> bool {
        use crate::section_shape::SectionShape;

        elem.kind == ElementKind::Beam
            && self.member_force_regime(elem) == ForceRegime::ConcentratedSpring
            && matches!(
                self.element_section(elem)
                    .and_then(|section| section.shape.as_ref()),
                Some(
                    SectionShape::SteelH { .. }
                        | SectionShape::SteelBox { .. }
                        | SectionShape::SteelPipe { .. }
                )
            )
            && self
                .element_material(elem)
                .is_some_and(|material| material.category == MaterialCategory::Steel)
    }
}

/// 材端曲げばねや壁せん断ばねなどに指定する部材の履歴則（復元力特性）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum HysteresisModel {
    /// 既定の履歴則。材端曲げばねでは [`default_member_hysteresis`] に従い、
    /// RC 造は武田型、S 造は標準型となる。
    #[default]
    Auto,
    /// 逆行型（常にスケルトン上、履歴ループなし）。
    Retrograde,
    /// 標準型。材端曲げばね（M–θ）では線形移動硬化（バイリニア）、
    /// 壁せん断ばね（Q–δ）では Masing 相似則を用いる。
    Standard,
    /// 原点指向型（除荷・再載荷は原点指向の割線）。
    OriginOriented,
    /// 最大点指向型（Clough 系。反対側の最大経験点を指向）。
    MaxPointOriented,
    /// 武田型（剛性低下型トリリニア。RC 梁の既定）。
    Takeda,
    /// 鉄骨大梁の座屈考慮履歴（耐力劣化型＋RO 除荷。局部/横/連成座屈）。
    SteelBuckling,
}

impl HysteresisModel {
    /// 表示用の日本語名。
    pub fn label(&self) -> &'static str {
        match self {
            HysteresisModel::Auto => "自動",
            HysteresisModel::Retrograde => "逆行型",
            HysteresisModel::Standard => "標準型",
            HysteresisModel::OriginOriented => "原点指向型",
            HysteresisModel::MaxPointOriented => "最大点指向型",
            HysteresisModel::Takeda => "武田型",
            HysteresisModel::SteelBuckling => "座屈考慮型",
        }
    }

    /// UI・列挙用の全候補。
    pub const ALL: [HysteresisModel; 7] = [
        HysteresisModel::Auto,
        HysteresisModel::Retrograde,
        HysteresisModel::Standard,
        HysteresisModel::OriginOriented,
        HysteresisModel::MaxPointOriented,
        HysteresisModel::Takeda,
        HysteresisModel::SteelBuckling,
    ];
}

/// 非線形解析の種別。履歴則の既定（`Auto` の解決先）と、部材個別指定の
/// どちらのスロット（増分用／時刻歴用）を参照するかの切替に用いる。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AnalysisKind {
    /// 増分解析（保有水平耐力計算・プッシュオーバー）。
    Incremental,
    /// 時刻歴応答解析（非線形動的解析）。
    TimeHistory,
}

/// 既定の部材曲げ履歴則（本実装の既定の非線形特性。各履歴則の原典による）。
/// 材端集中バネの曲げは **RC 造＝武田型（トリリニア）**、
/// **S 造＝標準型（バイリニア）** を既定とする。増分解析と非線形時刻歴の鋼材端 N–M 連成ばねは対象外。
/// ブレースの軸は S 造＝標準型。`rc_like` は RC（コンクリート系）か否か。
pub fn default_member_hysteresis(rc_like: bool) -> HysteresisModel {
    if rc_like {
        HysteresisModel::Takeda
    } else {
        HysteresisModel::Standard
    }
}

/// ファイバー断面のコンクリート除荷則の既定。
/// 増分解析は逆行型、時刻歴応答解析は原点指向型。
pub fn default_fiber_concrete_hysteresis(kind: AnalysisKind) -> HysteresisModel {
    match kind {
        AnalysisKind::Incremental => HysteresisModel::Retrograde,
        AnalysisKind::TimeHistory => HysteresisModel::OriginOriented,
    }
}

/// RC梁集中ばねで採用する明示基準分布。実応力分布を確認したという意味ではない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcBeamReference {
    /// 軸力の前提を保持していない旧入力。再指定が必要。
    AntisymmetricHalfMember,
    /// 軸力を見込まず、一定せん断・逆対称曲げ・同一の両半部材を基準とする。
    AntisymmetricHalfMemberWithoutAxialForce,
    /// 各端の半スパン基準。定着した上端協力筋 \[mm²\] は i, j 順で、未確認と 0 を区別する。
    DirectionalHalfSpan {
        slab_tension_area_mm2: [Option<u32>; 2],
    },
}

/// 部材の履歴則の指定。
/// 増分解析用（`rule`）と時刻歴応答解析用（`rule_th`）を別々に指定できる。
/// `rule_th = None` の解決規則は [`Model::member_hysteresis_th`] に従う。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct MemberHysteresisAttr {
    pub elem: ElemId,
    /// 増分解析（保有水平耐力計算）用の履歴則。
    pub rule: HysteresisModel,
    /// 時刻歴応答解析用の明示指定。
    #[serde(default)]
    pub rule_th: Option<HysteresisModel>,
    /// RC梁の明示基準（未指定は自動接続不可）。
    #[serde(default)]
    pub rc_beam_reference: Option<RcBeamReference>,
}
