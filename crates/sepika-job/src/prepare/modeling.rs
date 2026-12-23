//! 準備計算の方式判定と、入力モデル上の部材との対応。

use super::{PreparedFrameAnalysis, PreparedFrameMethod};
use sepika_core::ids::ElemId;
use sepika_core::model::{
    AnalysisKind, ElementData, ElementKind, HysteresisModel, Model, WallElementGeometry, WallPlate,
    WallSideColumnIndex, STEEL_NM_END_SPRING_LABEL,
};
use sepika_element::factory::{
    adopted_fiber_concrete_hysteresis, resolve_member_hysteresis, resolve_wall_shear_hysteresis,
    wall_side_column_input_issue_with_index, FrameAnalysisMethod,
};
use std::collections::BTreeMap;

/// 部材の解析モデル分類。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelClass {
    /// 弾性材（断面の降伏を考慮しない。静解析の全部材・増分解析の弾性梁など）。
    Elastic,
    /// 材端集中塑性（材端回転ばね）。剛床上で軸力変動が小さい梁のモデル化。
    ConcentratedPlastic,
    /// ファイバー要素（端部塑性化域・軸-曲げ連成）。軸力変動する柱などのモデル化。
    Fiber,
    /// 線形解析の耐震壁側柱。壁法線まわりの両端回転を解放する。
    SideColumnPin,
    /// 壁エレメント（耐震壁。壁エレメント置換モデル）。増分解析ではせん断降伏を考慮。
    Wall,
    /// フレーム内雑壁（耐震壁不成立。剛性を周辺の柱・梁へ算入する）。
    WallMisc,
    /// 周辺部材の剛性に算入しない壁版。
    WallPlateNoStiffness,
    /// 仕口パネル（柱梁接合部パネル）。
    Panel,
    /// トラス／軸材（ブレースなど軸剛性のみ）。
    Truss,
    /// ばね・ダンパー等その他の要素。
    Other,
    Unconfirmed,
}

/// 柱・梁は準備済みの方式から分類する。壁は同じモデルの側柱分類を使い、適用外なら理由を返す。
pub fn element_class(
    data: &ElementData,
    model: &Model,
    kind: Option<AnalysisKind>,
    prepared: Option<&PreparedFrameMethod>,
    side_columns: &WallSideColumnIndex,
) -> Result<ModelClass, String> {
    Ok(match data.kind {
        ElementKind::Beam => match prepared.map(|p| p.method) {
            Some(FrameAnalysisMethod::Elastic)
                if prepared.is_some_and(|p| p.wall_side_release && !p.elastic_wall_girder) =>
            {
                ModelClass::SideColumnPin
            }
            Some(FrameAnalysisMethod::Elastic) => ModelClass::Elastic,
            Some(FrameAnalysisMethod::ConcentratedSpring) => ModelClass::ConcentratedPlastic,
            Some(FrameAnalysisMethod::Fiber) => ModelClass::Fiber,
            _ => ModelClass::Unconfirmed,
        },
        ElementKind::Wall => {
            if let Some(reason) =
                wall_side_column_input_issue_with_index(data, model, kind, side_columns)
            {
                return Err(reason);
            }
            if sepika_element::wall::misc_wall::wall_is_seismic(data, model) {
                ModelClass::Wall
            } else if model
                .wall_attrs
                .iter()
                .find(|attr| attr.elem == data.id)
                .is_some_and(|attr| {
                    model
                        .stress_cfg
                        .rc_frame_stiffness
                        .slit
                        .weight_only(attr.slit)
                })
            {
                ModelClass::WallPlateNoStiffness
            } else {
                ModelClass::WallMisc
            }
        }
        ElementKind::PanelZone => ModelClass::Panel,
        ElementKind::Brace => ModelClass::Truss,
        ElementKind::NodalSpring | ElementKind::Damper => ModelClass::Other,
    })
}

/// 壁エレメントにならない壁版を、周辺部材への剛性算入の有無で分類する。
pub fn wall_plate_classes(model: &Model) -> impl Iterator<Item = (&WallPlate, ModelClass)> {
    let mut misc = None;
    model
        .wall_plates
        .iter()
        .filter(move |plate| !model.wall_plate_becomes_element(plate))
        .map(move |plate| {
            let targets = misc.get_or_insert_with(|| {
                sepika_element::wall::misc_wall::misc_stiffness_wall_plates(model)
                    .into_iter()
                    .collect::<std::collections::BTreeSet<_>>()
            });
            let class = if targets.contains(&plate.id) {
                ModelClass::WallMisc
            } else {
                ModelClass::WallPlateNoStiffness
            };
            (plate, class)
        })
}

pub struct WallModel {
    pub geometry: WallElementGeometry,
    pub nonlinear_rc: bool,
    pub plastic_zone_mm: Option<f64>,
    pub plastic_zone_ratio: Option<f64>,
}

/// 壁柱の幾何と片端の塑性化域。線形解析では塑性化域を持たず、幾何が決まらない場合は `None`。
pub fn wall_model(
    data: &ElementData,
    model: &Model,
    kind: Option<AnalysisKind>,
) -> Option<WallModel> {
    let geometry = sepika_core::model::wall_element_geometry(data, model)?;
    let plastic_zone_mm =
        kind.and_then(|_| sepika_element::wall::wall_element::wall_column_fiber_lp(data, model));
    Some(WallModel {
        nonlinear_rc: kind.is_some() && sepika_core::model::is_rc_wall(data, model),
        plastic_zone_ratio: plastic_zone_mm
            .filter(|_| geometry.h > 1e-9)
            .map(|lp| lp / geometry.h),
        plastic_zone_mm,
        geometry,
    })
}

pub struct FlexibleSpan {
    pub length_mm: f64,
    /// 各端の剛域長の材長に対する比。
    pub rigid_ratios: [f64; 2],
    /// i・j 端それぞれの塑性化域長の可撓長に対する比。
    pub plastic_zone_ratio: Option<[f64; 2]>,
}

/// 準備済みの剛域を優先し、方式判定の対象外なら入力の剛域長から可撓部を返す。
pub fn flexible_span(
    data: &ElementData,
    length_mm: f64,
    prepared: Option<&PreparedFrameMethod>,
) -> [FlexibleSpan; 2] {
    let arms = prepared
        .map(|p| [p.rigid_lengths_mm, p.rigid_z_mm])
        .unwrap_or_else(|| {
            sepika_element::frame::rigid_arm::resolved_arms_mm(&data.rigid_zone, length_mm)
        });
    std::array::from_fn(|axis| {
        let [i, j] = arms[axis];
        let flexible_mm = length_mm - i - j;
        FlexibleSpan {
            length_mm: flexible_mm,
            rigid_ratios: if length_mm > 1e-9 {
                [i / length_mm, j / length_mm]
            } else {
                [0.; 2]
            },
            plastic_zone_ratio: prepared.and_then(|p| p.plastic_zone_mm).map(|lp| {
                if flexible_mm > 1e-9 {
                    lp[axis].map(|zone| zone / flexible_mm)
                } else {
                    [0.; 2]
                }
            }),
        }
    })
}

pub enum AdoptedHysteresis {
    RcColumnSpring,
    SteelNmEndSpring,
    Rule(HysteresisModel),
}

fn spring_hysteresis(data: &ElementData, model: &Model, kind: AnalysisKind) -> AdoptedHysteresis {
    if model.uses_rc_column_springs(data, kind) {
        AdoptedHysteresis::RcColumnSpring
    } else if model.uses_steel_nm_end_springs(data) {
        AdoptedHysteresis::SteelNmEndSpring
    } else {
        AdoptedHysteresis::Rule(resolve_member_hysteresis(data, model, kind))
    }
}

/// 壁は面内せん断ばね、柱・梁は準備済み方式に対応する履歴則。対象外・方式未確定は `None`。
pub fn adopted_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
    prepared: Option<&PreparedFrameAnalysis>,
) -> Option<AdoptedHysteresis> {
    if data.kind == ElementKind::Wall {
        return Some(AdoptedHysteresis::Rule(resolve_wall_shear_hysteresis(
            data, model, kind,
        )));
    }
    match prepared?
        .decision(data.id, Some(kind))?
        .as_ref()
        .ok()?
        .method
    {
        FrameAnalysisMethod::Fiber => {
            adopted_fiber_concrete_hysteresis(data, model, kind).map(AdoptedHysteresis::Rule)
        }
        FrameAnalysisMethod::ConcentratedSpring => Some(spring_hysteresis(data, model, kind)),
        FrameAnalysisMethod::Elastic => None,
    }
}

#[derive(Default)]
pub struct EndSpringSummary {
    pub counts: BTreeMap<&'static str, u32>,
    /// 部材 ID、増分の個別指定、時刻歴の個別指定（未指定は None）。入力モデル順。
    pub overrides: Vec<(ElemId, HysteresisModel, Option<HysteresisModel>)>,
}

impl PreparedFrameAnalysis {
    /// 増分解析の材端集中ばねのみを集計する。鋼材端 N–M 連成ばねは個別指定を用いない。
    pub fn incremental_end_springs(&self, model: &Model) -> EndSpringSummary {
        let mut summary = EndSpringSummary::default();
        let kind = AnalysisKind::Incremental;
        for data in &model.elements {
            if !matches!(self.decision(data.id, Some(kind)), Some(Ok(decision))
                if decision.method == FrameAnalysisMethod::ConcentratedSpring)
            {
                continue;
            }
            let label = match spring_hysteresis(data, model, kind) {
                AdoptedHysteresis::RcColumnSpring => sepika_core::model::RC_COLUMN_SPRING_LABEL,
                AdoptedHysteresis::SteelNmEndSpring => STEEL_NM_END_SPRING_LABEL,
                AdoptedHysteresis::Rule(rule) => {
                    if let Some(specified) = model.member_hysteresis(data.id) {
                        summary.overrides.push((
                            data.id,
                            specified,
                            model.member_hysteresis_th_raw(data.id),
                        ));
                    }
                    rule.label()
                }
            };
            *summary.counts.entry(label).or_default() += 1;
        }
        summary
    }
}
