use std::fmt::Write;

use sepika_core::ids::ElemId;
use sepika_core::material_grade::rc_standard_deformed_rebar_fy;
use sepika_core::model::{ElementData, Material, MaterialCategory, Model};
use sepika_core::section_shape::{RebarPoint, RebarSize, SectionShape};

use super::rc_props::{rc_bar_props, RcBarProps, RcDirection};
use super::{
    RcUltimateBeamBondTensionSide, RcUltimateBondAxis, RcUltimateBondBar,
    RcUltimateBondConfinement, RcUltimateBondInput, RcUltimateBondPlacement, RcUltimateBondStress,
    RcUltimateThroughBarYield, StaticBeamHingeMechanism,
};
use crate::rc::bond::{beam_cast_down, casting_depth_mm};
use crate::rc::{beam_slab_unassigned, beam_supports_slab};

/// 配筋図で確認した一段の全本数、引張縁から主筋中心までの距離 [mm] と最不利な割裂面。
#[derive(Clone, Copy, Debug)]
pub struct RcUltimateBeamBondLayer {
    pub bar_count: u32,
    pub center_from_edge_mm: f64,
    pub confinement: RcUltimateBondConfinement,
}

/// 全数通し筋の矩形梁。スラブ付きは上下各一段に限る。強軸曲げ降伏を確認した最大曲げ断面について指定する。
#[derive(Clone, Copy, Debug)]
pub struct RcUltimateBeamThroughBond {
    /// i端内法面からの距離 [mm]。
    pub distance_from_i_face_mm: f64,
    /// 検定断面の符号付き強軸曲げ [N·mm]。正は下端引張。
    pub mz_nmm: f64,
    pub tension_side: RcUltimateBeamBondTensionSide,
    /// 両端曲げ降伏または一端曲げ降伏・他端弾性のみ。
    pub yielding: RcUltimateThroughBarYield,
    /// 内法長さ [mm]。
    pub clear_span_mm: f64,
    /// 引張側の全段に共通の有効せい [mm]。
    pub effective_depth_mm: f64,
    /// 鉄筋呼び名の数値 [mm]。
    pub bar_designation_mm: f64,
    /// 確認した実降伏強度または強度上昇を考慮した設計用降伏応力度 [N/mm²]。
    pub design_yield_stress_mpa: f64,
    /// 外側、内側の順。該当する段の最不利面が未確認なら None。一段配筋の内側も None。
    pub layers: [Option<RcUltimateBeamBondLayer>; 2],
    /// 指定断面と引張側で必要な付着照査を代表できる場合だけ true。
    pub represents_all_bond_checks: bool,
}

/// 引張側の一段の照査結果。位置は引張縁から主筋中心までの距離 [mm]。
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
    /// i端内法面からの距離 [mm]。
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
        super::RcBondAdoption::from_checks(margin, self.unchecked_reason, true, None)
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
        if let Some((n, _)) = self.controlling_layer() {
            let _ = write!(detail, "、算定済みの最小余裕度は{n}段目");
        }
        detail
    }
}

impl RcUltimateBeamThroughBond {
    /// 確認済みの検定断面について付着だけを照査する。部材や共通条件が不明な場合は理由を返す。
    pub fn check_member(
        self,
        model: &Model,
        id: ElemId,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        let elem = model.element(id).ok_or("付着照査の部材を確認できません")?;
        let shape = model
            .element_section(elem)
            .and_then(|s| s.shape.as_ref())
            .ok_or("付着照査の断面を確認できません")?;
        let mat = model
            .element_material(elem)
            .ok_or("付着照査の材料を確認できません")?;
        let span = crate::rc::rc_member_clear_span(elem, model).ok();
        self.check(model, elem, shape, mat, span, None)
    }

    pub(super) fn check(
        self,
        model: &Model,
        elem: &ElementData,
        shape: &SectionShape,
        mat: &Material,
        clear_span: Option<f64>,
        mechanism: Option<StaticBeamHingeMechanism>,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        let SectionShape::RcBeamRect { b, d, rebar } = shape else {
            return Err("通し筋の段別付着照査は矩形RC梁に限ります");
        };
        if (rebar.top.len() != 1 || rebar.bottom.len() != 1)
            && (beam_supports_slab(model, elem) || beam_slab_unassigned(model, elem))
        {
            return Err("二段配筋ではスラブのない矩形単独梁であることを確認してください");
        }
        if !matches!(
            self.yielding,
            RcUltimateThroughBarYield::BothEnds | RcUltimateThroughBarYield::OneEndWithOtherElastic
        ) {
            return Err(
                "通し筋の段別付着照査には両端曲げ降伏または一端曲げ降伏・他端弾性の確認が必要です",
            );
        }
        if [&rebar.top, &rebar.bottom]
            .iter()
            .any(|side| !(1..=2).contains(&side.len()))
        {
            return Err("通し筋の段別付着照査は上下各一段または二段に限ります");
        }
        let top = self.tension_side == RcUltimateBeamBondTensionSide::Top;
        if !self.mz_nmm.is_finite() || self.mz_nmm == 0.0 || (self.mz_nmm < 0.0) != top {
            return Err("付着検定断面の強軸曲げと引張側の一致を確認できません");
        }
        let span = clear_span.ok_or("付着照査の内法長さを確認できません")?;
        if !(0.0..=span).contains(&self.distance_from_i_face_mm) {
            return Err("付着検定断面の位置が部材の内法区間にありません");
        }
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
        let mut layers = Vec::new();
        for row in bars
            .chunk_by(|a, b| a.y == b.y)
            .filter(|row| (row[0].y > 0.0) == top)
        {
            let index = layers.len();
            let center_from_edge_mm = d / 2.0 - row[0].y.abs();
            let is_upper =
                |bar| casting_depth_mm(bar, down, [b / 2.0, d / 2.0], [[0.0; 2]; 2]) >= 300.0;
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
                    cutoff_unnecessary_distance_mm: None,
                    yielding: self.yielding,
                },
                axis: RcUltimateBondAxis::Strong,
                bar_designation_mm: self.bar_designation_mm,
                effective_depth_mm: props.d_eff,
                design_yield_stress_mpa: Some(self.design_yield_stress_mpa),
                placement,
                confinement: None,
            };
            let stress = self.layers[index]
                .ok_or("この段の最不利な付着割裂面を確認できません")
                .and_then(|layer| layer.checked_plane(row, center_from_edge_mm, props))
                .and_then(|plane| {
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
                });
            layers.push(RcUltimateBeamBondLayerCheck {
                bar_count: row.len() as u32,
                center_from_edge_mm,
                placement,
                stress,
            });
        }
        if layers.is_empty() || (layers.len() == 1 && self.layers[1].is_some()) {
            return Err("指定した付着照査の段と引張側の配筋段が一致しません");
        }
        let unchecked_reason = layers
            .iter()
            .find_map(|layer| layer.stress.err())
            .or((!self.represents_all_bond_checks)
                .then_some("指定断面・引張側で必要な段別付着照査を代表できるか確認できません"));
        Ok(RcUltimateBeamThroughBondCheck {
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
