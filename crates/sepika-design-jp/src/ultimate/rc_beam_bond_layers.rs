use std::fmt::Write;

use super::{RcBeamCutoffCheck, RcSecondLayerCutoff};
use sepika_core::ids::ElemId;
use sepika_core::material_grade::rc_standard_deformed_rebar_fy;
use sepika_core::model::{ElementData, MaterialCategory, Model};
use sepika_core::section_shape::{RebarPoint, RebarSize, SectionShape};

use super::rc_props::{rc_bar_props, RcBarProps, RcDirection};
use super::RcSecondLayerBar;
use super::{
    RcUltimateBeamBondTensionSide, RcUltimateBondAxis, RcUltimateBondBar,
    RcUltimateBondConfinement, RcUltimateBondInput, RcUltimateBondPlacement, RcUltimateBondStress,
    RcUltimateThroughBarYield, StaticBeamHingeMechanism,
};
use crate::rc::bond::{beam_cast_down, bond_beam_shape, casting_depth_mm, BeamBondStations};

/// 配筋図で確認した一段の全本数、引張縁から主筋中心までの距離 \[mm\] と最不利な割裂面。
#[derive(Clone, Copy, Debug)]
pub struct RcUltimateBeamBondLayer {
    pub bar_count: u32,
    pub center_from_edge_mm: f64,
    pub confinement: RcUltimateBondConfinement,
}

/// 矩形梁の強軸曲げ降伏を確認した最大曲げ断面。二段目の打切りは配筋詳細を別途指定する。
#[derive(Clone, Copy, Debug)]
pub struct RcUltimateBeamThroughBond {
    /// i端内法面からの距離 \[mm\]。
    pub distance_from_i_face_mm: f64,
    /// 検定断面の符号付き強軸曲げ [N·mm]。正は下端引張。
    pub mz_nmm: f64,
    pub tension_side: RcUltimateBeamBondTensionSide,
    /// 両端曲げ降伏または一端曲げ降伏・他端弾性のみ。
    pub yielding: RcUltimateThroughBarYield,
    /// 内法長さ \[mm\]。
    pub clear_span_mm: f64,
    /// 引張側の全段に共通の有効せい \[mm\]。
    pub effective_depth_mm: f64,
    /// 鉄筋呼び名の数値 \[mm\]。
    pub bar_designation_mm: f64,
    /// 確認した実降伏強度または強度上昇を考慮した設計用降伏応力度 [N/mm²]。
    pub design_yield_stress_mpa: f64,
    /// 外側、内側の順。該当する段の最不利面が未確認なら None。一段配筋の内側も None。
    pub layers: [Option<RcUltimateBeamBondLayer>; 2],
    /// 指定断面と引張側で必要な付着照査を代表できる場合だけ true。
    pub represents_all_bond_checks: bool,
}

/// 引張側の一段の照査結果。位置は引張縁から主筋中心までの距離 \[mm\]。
#[derive(Clone, Copy, Debug)]
pub struct RcUltimateBeamBondLayerCheck {
    pub bar_count: u32,
    pub center_from_edge_mm: f64,
    pub placement: RcUltimateBondPlacement,
    pub stress: Result<RcUltimateBondStress, &'static str>,
}

/// 曲げ降伏梁の付着検定断面と、外側から順に並べた各段の結果。
#[derive(Clone, Debug)]
pub struct RcUltimateBeamThroughBondCheck {
    /// 二段目を打ち切る場合の各組の内訳。各段の stress には算定できた最小余裕度の組を示す。
    pub cutoff: Option<RcBeamCutoffCheck>,
    pub(super) cutoff_absent: bool,
    /// i端内法面からの距離 \[mm\]。
    pub distance_from_i_face_mm: f64,
    pub tension_side: RcUltimateBeamBondTensionSide,
    pub layers: Vec<RcUltimateBeamBondLayerCheck>,
    /// 必要な段又は断面の代表性を確認できない理由。不適合との併存もある。
    pub unchecked_reason: Option<&'static str>,
}

impl RcUltimateBeamThroughBondCheck {
    /// 算定できた段で余裕度が最小の段番号（外側が1）と応力度。全段未算定なら None。
    pub fn controlling_layer(&self) -> Option<(usize, RcUltimateBondStress)> {
        self.layers
            .iter()
            .enumerate()
            .filter_map(|(i, layer)| layer.stress.ok().map(|s| (i + 1, s)))
            .min_by(|(_, a), (_, b)| a.margin().total_cmp(&b.margin()))
    }

    /// 未算定の段や代表性の未確認があっても、確認できた不適合を優先する。
    pub fn bond_adoption(&self) -> super::RcBondAdoption {
        let margin = self.controlling_layer().map(|(_, s)| s.margin());
        super::RcBondAdoption::from_checks(
            margin,
            self.unchecked_reason,
            self.cutoff_absent,
            self.cutoff
                .as_ref()
                .and_then(RcBeamCutoffCheck::development_length_ok),
        )
    }

    /// 検定位置、引張側、各段の算定結果と支配段を表示する。
    pub fn detail(&self) -> String {
        let mut detail = String::new();
        let side = match self.tension_side {
            RcUltimateBeamBondTensionSide::Top => "上端",
            RcUltimateBeamBondTensionSide::Bottom => "下端",
        };
        let _ = write!(
            detail,
            "i端内法面から {:.3} mm、{side}引張",
            self.distance_from_i_face_mm
        );
        for (i, layer) in self.layers.iter().enumerate() {
            let _ = write!(detail, "、{}段目 ", i + 1);
            match layer.stress {
                Ok(s) => detail.push_str(&s.detail()),
                Err(reason) => {
                    let _ = write!(detail, "未算定（{reason}）");
                }
            }
        }
        if let Some(cutoff) = &self.cutoff {
            detail.push('。');
            detail.push_str(&cutoff.detail());
        }
        if let Some((n, _)) = self.controlling_layer() {
            let _ = write!(detail, "、算定済みの最小余裕度は{n}段目");
        }
        detail
    }
}

impl RcUltimateBeamThroughBond {
    /// 全数通し筋の検定断面について付着だけを照査する。部材や共通条件が不明な場合は理由を返す。
    pub fn check_member(
        self,
        model: &Model,
        id: ElemId,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        self.check_member_with_layout(model, id, None)
    }

    /// 二段目の打切りを含む場合に配筋詳細を指定する。None は全数通し筋を表す。
    pub fn check_member_with_layout(
        self,
        model: &Model,
        id: ElemId,
        layout: Option<&RcSecondLayerCutoff>,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        let elem = model.element(id).ok_or("付着照査の部材を確認できません")?;
        let span = BeamBondStations::read(model, elem)?.span_mm;
        self.check(model, elem, Some(span), None, layout)
    }

    pub(super) fn check(
        self,
        model: &Model,
        elem: &ElementData,
        clear_span: Option<f64>,
        mechanism: Option<StaticBeamHingeMechanism>,
        layout: Option<&RcSecondLayerCutoff>,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        let top = self.tension_side == RcUltimateBeamBondTensionSide::Top;
        if !self.mz_nmm.is_finite() || self.mz_nmm == 0.0 || (self.mz_nmm < 0.0) != top {
            return Err("付着検定断面の強軸曲げと引張側の一致を確認できません");
        }
        self.check_reinforcement(model, elem, clear_span, mechanism, layout)
    }

    pub(super) fn check_reinforcement(
        self,
        model: &Model,
        elem: &ElementData,
        clear_span: Option<f64>,
        mechanism: Option<StaticBeamHingeMechanism>,
        layout: Option<&RcSecondLayerCutoff>,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        // 終局強度の検定用に断面を差し替えた部材では、中央や未指定端の配筋を復元できない。
        let elem = model
            .element(elem.id)
            .ok_or("付着照査の部材を確認できません")?;
        let span = clear_span.ok_or("付着照査の内法長さを確認できません")?;
        let shape = bond_beam_shape(model, elem, span, self.distance_from_i_face_mm)?;
        let mat = model
            .element_material(elem)
            .ok_or("付着照査の材料を確認できません")?;
        let SectionShape::RcBeamRect { b, d, rebar } = shape else {
            return Err("段別付着照査は矩形RC梁に限ります");
        };
        if !matches!(
            self.yielding,
            RcUltimateThroughBarYield::BothEnds | RcUltimateThroughBarYield::OneEndWithOtherElastic
        ) {
            return Err("段別付着照査には両端曲げ降伏または一端曲げ降伏・他端弾性の確認が必要です");
        }
        if [&rebar.top, &rebar.bottom]
            .iter()
            .any(|side| !(1..=2).contains(&side.len()))
        {
            return Err("段別付着照査は上下各一段または二段に限ります");
        }
        let top = self.tension_side == RcUltimateBeamBondTensionSide::Top;
        if let Some(mechanism) = mechanism {
            if matches!(
                self.yielding,
                RcUltimateThroughBarYield::OneEndWithOtherElastic
            ) {
                return Err("一端曲げ降伏の付着入力と梁の両端曲げ降伏機構が矛盾します");
            }
            let i_top = mechanism == StaticBeamHingeMechanism::ITopJBottom;
            if (self.distance_from_i_face_mm == 0.0 && top != i_top)
                || (self.distance_from_i_face_mm == span && top == i_top)
            {
                return Err("付着検定断面の引張側と梁端の曲げ降伏機構が矛盾します");
            }
        }
        let props = rc_bar_props(shape, RcDirection::Strong, top)
            .ok_or("付着照査の主筋配置を確認できません")?;
        if !matches_mm(self.clear_span_mm, span)
            || !matches_mm(self.effective_depth_mm, props.d_eff)
            || self.bar_designation_mm != rebar.main_dia.designation_or_diameter_mm()
        {
            return Err("段別付着照査の内法長さ・有効せい・鉄筋呼び名がモデルと一致しません");
        }
        if mat.category != MaterialCategory::Concrete {
            return Err("段別付着照査のコンクリート区分を確認できません");
        }
        let fy = model
            .element_rebar_material(elem)
            .filter(|m| crate::material_strength::main_rebar_category_issue(Some(m)).is_none())
            .and_then(|m| rc_standard_deformed_rebar_fy(m, rebar.main_dia))
            .ok_or("段別付着照査には材種と基準強度が一致するD41以下のJIS異形鉄筋が必要です")?;
        if !self.design_yield_stress_mpa.is_finite() || self.design_yield_stress_mpa < fy {
            return Err("規格降伏強度以上の設計用降伏応力度を確認できません");
        }

        let down = beam_cast_down(model, elem)?;
        let bars = rebar
            .bar_positions(*b, *d)
            .map_err(|_| "主筋位置を確認できません")?;
        let counts = if top { &rebar.top } else { &rebar.bottom };
        let mut cutoff = layout
            .map(|layout| {
                let geometry = BeamBondStations::read(model, elem)?;
                RcBeamCutoffCheck::prepare(
                    layout,
                    self,
                    counts,
                    span,
                    props.d_eff,
                    geometry.cutoff_mm(self.distance_from_i_face_mm, top, rebar.main_dia),
                    geometry.central_bottom(self.distance_from_i_face_mm, top),
                )
            })
            .transpose()?;
        let mut layers = Vec::new();
        for row in bars
            .chunk_by(|a, b| a.y == b.y)
            .filter(|row| (row[0].y > 0.0) == top)
        {
            let index = layers.len();
            if counts.get(index).copied() != Some(row.len() as u32) {
                return Err("検定断面の配筋段と生成した主筋位置が一致しません");
            }
            let center_from_edge_mm = d / 2.0 - row[0].y.abs();
            let is_upper = |bar| {
                crate::material_strength::is_top_cast(casting_depth_mm(
                    bar,
                    down,
                    [b / 2.0, d / 2.0],
                    [[0.0; 2]; 2],
                ))
            };
            let upper = is_upper(row[0]);
            let placement = if row.iter().any(|&bar| is_upper(bar) != upper) {
                RcUltimateBondPlacement::Unverified
            } else if upper {
                RcUltimateBondPlacement::TopCast
            } else {
                RcUltimateBondPlacement::Other
            };
            let input = RcUltimateBondInput {
                bar: RcUltimateBondBar::Through {
                    clear_span_mm: span,
                    cutoff_unnecessary_distance_mm: cutoff
                        .as_ref()
                        .map(RcBeamCutoffCheck::through_distance_mm),
                    yielding: self.yielding,
                },
                axis: RcUltimateBondAxis::Strong,
                bar_designation_mm: self.bar_designation_mm,
                effective_depth_mm: props.d_eff,
                design_yield_stress_mpa: Some(self.design_yield_stress_mpa),
                placement,
                confinement: None,
            };
            let plane = self.layers[index]
                .ok_or("この段の最不利な付着割裂面を確認できません")
                .and_then(|layer| layer.checked_plane(row, center_from_edge_mm, props));
            let stress = if let (1, Some(cutoff), Some(layout)) = (index, cutoff.as_mut(), layout) {
                cutoff.check_inner(layout, input, mat, span, plane)
            } else {
                plane.and_then(|plane| {
                    RcUltimateBondInput {
                        confinement: Some(plane),
                        ..input
                    }
                    .check_for_layer(
                        mat.fc.unwrap_or(f64::NAN),
                        mat.concrete_class,
                        props.d_eff,
                        index == 0,
                    )?
                    .stress
                })
            };
            layers.push(RcUltimateBeamBondLayerCheck {
                bar_count: row.len() as u32,
                center_from_edge_mm,
                placement,
                stress,
            });
        }
        if layers.is_empty()
            || layers.len() != counts.len()
            || (layers.len() == 1 && self.layers[1].is_some())
        {
            return Err("指定した付着照査の段と引張側の配筋段が一致しません");
        }
        let compatible = crate::rc::bond::through_counts(model, elem).is_ok_and(|through| {
            counts.iter().enumerate().all(|(index, &count)| {
                let n = if index == 1 {
                    layout.map_or(count as usize, |layout| {
                        layout
                            .bars
                            .iter()
                            .filter(|&&bar| bar == RcSecondLayerBar::Through)
                            .count()
                    })
                } else {
                    count as usize
                };
                n <= through[usize::from(!top)]
                    .get(index)
                    .copied()
                    .unwrap_or_default() as usize
            })
        });
        let position_dependent = super::rc_check::position_dependent_reinforcement(model, elem);
        let unchecked_reason = layers
            .iter()
            .find_map(|layer| layer.stress.err())
            .or_else(|| cutoff.as_ref().and_then(RcBeamCutoffCheck::issue))
            .or((position_dependent && cutoff.is_none())
                .then_some(super::rc_check::REPRESENTATION_ISSUE))
            .or((!compatible).then_some("通し筋の径または本数がほかの断面の配筋と整合しません"))
            .or((!self.represents_all_bond_checks)
                .then_some("指定断面・引張側で必要な段別付着照査を代表できるか確認できません"));
        Ok(RcUltimateBeamThroughBondCheck {
            cutoff_absent: cutoff.is_none() && !position_dependent,
            cutoff,
            distance_from_i_face_mm: self.distance_from_i_face_mm,
            tension_side: self.tension_side,
            layers,
            unchecked_reason,
        })
    }
}

fn matches_mm(value: f64, model: f64) -> bool {
    value.is_finite() && (value - model).abs() <= 1e-9 * model
}

impl RcUltimateBeamBondLayer {
    fn checked_plane(
        self,
        row: &[RebarPoint],
        center_mm: f64,
        props: RcBarProps,
    ) -> Result<RcUltimateBondConfinement, &'static str> {
        if self.bar_count as usize != row.len() || !matches_mm(self.center_from_edge_mm, center_mm)
        {
            return Err("付着検定断面の段の位置・主筋本数がモデルと一致しません");
        }
        let plane = self.confinement;
        if !(1..=self.bar_count).contains(&plane.splitting_plane_bar_count) {
            return Err("付着割裂面の主筋本数が対象段の範囲外です");
        }
        let RebarSize::Standard(size) = props.main_dia else {
            return Err("段別付着照査の主筋呼び名を確認できません");
        };
        let diameter = size.nominal_diameter_mm();
        let spacing = row
            .windows(2)
            .map(|pair| (pair[1].x - pair[0].x).abs() - diameter)
            .fold(f64::INFINITY, f64::min);
        let cover = row
            .iter()
            .map(|bar| props.b_dir / 2.0 - bar.x.abs())
            .fold(center_mm, f64::min)
            - diameter / 2.0;
        plane.checked_limits(props, spacing, cover)
    }
}
