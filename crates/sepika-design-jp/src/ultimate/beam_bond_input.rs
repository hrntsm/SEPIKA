//! RC梁の段別付着照査用入力。
use super::{
    RcSecondLayerCutoff, RcUltimateBeamBondLayer, RcUltimateBeamBondTensionSide,
    RcUltimateBeamThroughBond, RcUltimateBeamThroughBondCheck, RcUltimateBondConfinement,
    RcUltimateBondTransverseRebar, RcUltimateThroughBarYield,
};
use crate::rc::bond::{bond_beam_shape, BeamBondStations};
use sepika_core::model::Model;
use sepika_core::{ids::ElemId, section_shape::SectionShape};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum Plane {
    #[default]
    Unconfirmed,
    Unreinforced,
    Reinforced,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Layer {
    pub plane: Plane,
    pub clear_mm: f64,
    pub cover_mm: f64,
    pub count: u32,
    pub area_mm2: f64,
    pub spacing_mm: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BeamInput {
    pub through: bool,
    pub cutoff: Option<RcSecondLayerCutoff>,
    pub both_ends: Option<bool>,
    pub top: Option<bool>,
    pub distance_mm: f64,
    pub mz_kn_m: f64,
    pub fy_mpa: f64,
    pub layers: [Layer; 2],
    pub representative: bool,
    pub basis: String,
}

#[derive(Serialize)]
pub struct BeamSection {
    pub span_mm: f64,
    pub depth_mm: f64,
    pub diameter_mm: f64,
    pub rows: Vec<(u32, f64)>,
    pub clear_midpoint: bool,
    pub central_bottom: bool,
    /// i・j 側の打切り位置までの符号付き距離 \[mm\]。検定断面に未到達なら負。
    pub cutoff_mm: [Option<f64>; 2],
}

/// 全長同一の一段配筋を両端曲げ降伏として、実応力の符号によらず指定側で照査する。
pub(crate) fn through_bar_stress(
    model: &Model,
    id: ElemId,
    top: bool,
) -> Result<(f64, super::RcUltimateBondStress), &'static str> {
    use sepika_core::material_grade::{
        material_strength_factor_main_rebar, rc_standard_deformed_rebar_fy,
    };
    let elem = model.element(id).ok_or("梁を確認できません")?;
    let Some(SectionShape::RcBeamRect { b, d, rebar }) =
        model.element_section(elem).and_then(|s| s.shape.as_ref())
    else {
        return Err("矩形RC梁が必要です");
    };
    if rebar.stirrup.legs != 2 || rebar.top.len() != 1 || rebar.bottom.len() != 1 {
        return Err("上下各一段・あばら筋2肢が必要です");
    }
    let count = if top { rebar.top[0] } else { rebar.bottom[0] };
    if count < 2 {
        return Err("割裂面の主筋が2本未満です");
    }
    let main = model
        .element_rebar_material(elem)
        .ok_or("主筋材料が未設定です")?;
    let fy_mpa = rc_standard_deformed_rebar_fy(main, rebar.main_dia)
        .ok_or("規格主筋ではありません")?
        * material_strength_factor_main_rebar(main);
    let sepika_core::section_shape::RebarSize::Standard(size) = rebar.main_dia else {
        return Err("規格主筋ではありません");
    };
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "主筋位置を確認できません")?;
    let row = bars
        .chunk_by(|a, b| a.y == b.y)
        .find(|row| (row[0].y > 0.) == top)
        .ok_or("主筋列がありません")?;
    let clear_mm = row
        .windows(2)
        .map(|p| (p[1].x - p[0].x).abs() - size.nominal_diameter_mm())
        .fold(f64::INFINITY, f64::min);
    let input = BeamInput {
        through: true,
        both_ends: Some(true),
        top: Some(top),
        fy_mpa,
        representative: true,
        layers: [
            Layer {
                plane: Plane::Reinforced,
                count,
                clear_mm,
                cover_mm: rebar.cover,
                area_mm2: rebar.aw_mm2(),
                spacing_mm: rebar.stirrup.pitch,
            },
            Layer::default(),
        ],
        ..Default::default()
    };
    let demand = input.demand(model, id)?;
    let span_mm = demand.clear_span_mm;
    let check = demand.check_reinforcement(model, elem, Some(span_mm), None, None)?;
    if let Some(reason) = check.unchecked_reason {
        return Err(reason);
    }
    Ok((span_mm, check.layers[0].stress?))
}

impl BeamSection {
    pub fn stations(model: &Model, id: ElemId) -> Result<[[Self; 2]; 3], &'static str> {
        let elem = model.element(id).ok_or("梁を確認できません")?;
        let stations = BeamBondStations::read(model, elem)?;
        let pair = |x_mm| -> Result<_, &'static str> {
            Ok([
                Self::at(model, elem, &stations, true, x_mm)?,
                Self::at(model, elem, &stations, false, x_mm)?,
            ])
        };
        Ok([
            pair(0.)?,
            pair(stations.center_mm)?,
            pair(stations.span_mm)?,
        ])
    }

    pub fn read(
        model: &Model,
        id: ElemId,
        top: bool,
        distance_mm: f64,
    ) -> Result<Self, &'static str> {
        let elem = model.element(id).ok_or("梁を確認できません")?;
        let stations = BeamBondStations::read(model, elem)?;
        Self::at(model, elem, &stations, top, distance_mm)
    }
    fn at(
        model: &Model,
        elem: &sepika_core::model::ElementData,
        stations: &BeamBondStations,
        top: bool,
        distance_mm: f64,
    ) -> Result<Self, &'static str> {
        let span_mm = stations.span_mm;
        let SectionShape::RcBeamRect { b, d, rebar } =
            bond_beam_shape(model, elem, span_mm, distance_mm)?
        else {
            return Err("矩形RC梁を選択してください");
        };
        if [&rebar.top, &rebar.bottom]
            .iter()
            .any(|v| !(1..=2).contains(&v.len()))
        {
            return Err("上下各一段又は二段の配筋を指定してください");
        }
        let bars = rebar
            .bar_positions(*b, *d)
            .map_err(|_| "主筋配置を確認できません")?;
        let rows = bars
            .chunk_by(|a, b| a.y == b.y)
            .filter(|row| (row[0].y > 0.) == top)
            .map(|row| (row.len() as u32, d / 2. - row[0].y.abs()))
            .collect();
        Ok(Self {
            span_mm,
            depth_mm: if top {
                rebar.top_effective_depth(*d)
            } else {
                rebar.bottom_effective_depth(*d)
            },
            diameter_mm: rebar.main_dia.designation_or_diameter_mm(),
            rows,
            cutoff_mm: stations.cutoff_mm(distance_mm, top, rebar.main_dia),
            clear_midpoint: stations.general_girder,
            central_bottom: stations.central_bottom(distance_mm, top),
        })
    }
}

impl Layer {
    pub fn confinement(self) -> Option<RcUltimateBondConfinement> {
        if self.clear_mm <= 0. || self.cover_mm <= 0. {
            return None;
        }
        Some(RcUltimateBondConfinement {
            clear_spacing_mm: self.clear_mm,
            minimum_cover_mm: self.cover_mm,
            splitting_plane_bar_count: self.count,
            transverse_rebar: match self.plane {
                Plane::Unconfirmed => return None,
                Plane::Unreinforced => None,
                Plane::Reinforced => Some(RcUltimateBondTransverseRebar {
                    area_mm2: self.area_mm2,
                    spacing_mm: self.spacing_mm,
                }),
            },
        })
    }
}

impl BeamInput {
    pub fn demand(
        &self,
        model: &Model,
        id: ElemId,
    ) -> Result<RcUltimateBeamThroughBond, &'static str> {
        if self.through == self.cutoff.is_some() {
            return Err("全数通し筋又は二段目の打切りを選択してください");
        }
        let top = self.top.ok_or("引張側を選択してください")?;
        let section = BeamSection::read(model, id, top, self.distance_mm)?;
        let mut layers = [None; 2];
        for (i, &(bar_count, center_from_edge_mm)) in section.rows.iter().enumerate() {
            layers[i] = self.layers[i]
                .confinement()
                .map(|confinement| RcUltimateBeamBondLayer {
                    bar_count,
                    center_from_edge_mm,
                    confinement,
                });
        }
        Ok(RcUltimateBeamThroughBond {
            distance_from_i_face_mm: self.distance_mm,
            mz_nmm: self.mz_kn_m * 1e6,
            tension_side: if top {
                RcUltimateBeamBondTensionSide::Top
            } else {
                RcUltimateBeamBondTensionSide::Bottom
            },
            yielding: match self.both_ends.ok_or("曲げ降伏条件を選択してください")? {
                true => RcUltimateThroughBarYield::BothEnds,
                false => RcUltimateThroughBarYield::OneEndWithOtherElastic,
            },
            clear_span_mm: section.span_mm,
            effective_depth_mm: section.depth_mm,
            bar_designation_mm: section.diameter_mm,
            design_yield_stress_mpa: self.fy_mpa,
            layers,
            represents_all_bond_checks: self.representative,
        })
    }

    pub fn check(
        &self,
        model: &Model,
        id: ElemId,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        self.demand(model, id)?
            .check_member_with_layout(model, id, self.cutoff.as_ref())
    }

    pub fn cutoff_basis(&self) -> String {
        let Some(layout) = &self.cutoff else {
            return String::new();
        };
        let mut text = format!(
            "。一段目全数通し・二段目1段階、検定断面の曲げ {} kN·m、設計用降伏応力度 {} N/mm²",
            self.mz_kn_m, self.fy_mpa
        );
        for (side, point) in ["i", "j"].into_iter().zip(&layout.intersections) {
            let Some(point) = point else {
                continue;
            };
            text.push_str(&format!("。{side}端側 通し筋だけの許容曲げ {} kN·m、交点 i端内法面から {} mm、曲げ {} kN·m、参照資料 {}",
                point.allowable_kn_m,point.position_mm,point.moment_kn_m,point.reference));
        }
        text
    }
}
