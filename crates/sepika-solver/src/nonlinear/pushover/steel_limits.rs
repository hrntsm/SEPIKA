use sepika_core::{ids::ElemId, model::Model};
use sepika_element::behavior::{ElementBehavior, LoadedFrameResponse};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SteelLimitKind {
    BeamUniformBracing,
    BeamWidthThickness,
    BeamLateralBuckling,
    BeamPlasticBracing,
    ColumnWidthThickness,
    ColumnStrength,
    ColumnPlasticRotation,
    ShearGuidelineRatio,
    ShearWithBending,
    MemberUse,
    BeamBracedByLayout,
    ShortShearSpanWarning,
}

impl SteelLimitKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::BeamWidthThickness | Self::ColumnWidthThickness => "幅厚比",
            Self::BeamUniformBracing => "保有耐力横補剛（均等配置）",
            Self::BeamBracedByLayout => "均等配置を適用した補剛区間",
            Self::BeamLateralBuckling => "梁の横座屈耐力",
            Self::BeamPlasticBracing => "梁の塑性回転と補剛間隔",
            Self::ColumnStrength => "柱の部材耐力（一次応力、P–Δは別途照査）",
            Self::ColumnPlasticRotation => "柱の塑性回転（一次応力、P–Δは別途照査）",
            Self::ShearGuidelineRatio => "せん断による曲げ耐力低下の省略条件",
            Self::ShortShearSpanWarning => "警告　式(3.6.1)により曲げ耐力低下を省略しました。短いシアスパンでは曲げ耐力を過大評価するおそれがあります。中間荷重を含む曲げ分布を確認してください。",
            Self::ShearWithBending => "せん断と曲げの相互作用",
            Self::MemberUse => "鋼部材の断面用途",
        }
    }
}

/// 鋼梁・鋼柱の同一載荷状態の照査。区間は実材軸i端起点 [mm]。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SteelLimitCheck {
    pub member: ElemId,
    /// せん断と曲げの材端照査では true が i端、false が j端。
    #[serde(default)]
    pub at_i: Option<bool>,
    pub interval_mm: Option<[f64; 2]>,
    pub kind: SteelLimitKind,
    /// 1.0 が限度。算定条件が確認できなければ None。
    pub ratio: Option<f64>,
    pub detail: String,
    /// 部材耐力が全塑性耐力より先行するため限度への到達で打ち切る。
    pub stop_at_capacity: bool,
    /// 塑性回転の条件が成立しないi/j可撓端。
    pub ends: [bool; 2],
}

/// 確定前の応答を照査し、上限に到達した場合は打切り理由を返す。
pub trait SteelEvaluation {
    fn new(model: &Model) -> Self
    where
        Self: Sized;
    fn needs_responses(&self) -> bool;
    fn initial_checks(&self) -> &[SteelLimitCheck];
    fn material_issue(&self, model: &Model) -> Option<String>;
    fn evaluate_step(
        &self,
        model: &Model,
        responses: &[Option<LoadedFrameResponse>],
        behaviors: &[Box<dyn ElementBehavior>],
    ) -> Vec<SteelLimitCheck>;
    fn stop_reason(
        &self,
        behaviors: &[Box<dyn ElementBehavior>],
        checks: &[SteelLimitCheck],
    ) -> Option<String>;
    fn prevents_adoption(&self, check: &SteelLimitCheck) -> bool;
}
