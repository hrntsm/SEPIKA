use super::*;
use sepika_core::model::Model;
use sepika_design_jp::ultimate::{
    RcBeamCutoffBond, RcSecondLayerCutoff, RcUltimateBeamBondLayer, RcUltimateBeamBondTensionSide,
    RcUltimateBeamThroughBond, RcUltimateBeamThroughBondCheck, RcUltimateBondConfinement,
    RcUltimateBondDemand, RcUltimateBondTransverseRebar, RcUltimateThroughBarYield,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(super) enum Plane {
    #[default]
    Unconfirmed,
    Unreinforced,
    Reinforced,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(super) struct Layer {
    pub plane: Plane,
    pub clear_mm: f64,
    pub cover_mm: f64,
    pub count: u32,
    pub area_mm2: f64,
    pub spacing_mm: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(super) struct BeamInput {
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

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct BeamRecord {
    input: BeamInput,
    digest: String,
    pub(super) failed: bool,
}

#[derive(Serialize)]
pub(super) struct BeamSection {
    pub span_mm: f64,
    pub depth_mm: f64,
    pub diameter_mm: f64,
    pub rows: Vec<(u32, f64)>,
}

impl BeamSection {
    pub(super) fn read(model: &Model, id: ElemId, top: bool) -> Result<Self, &'static str> {
        let elem = model.element(id).ok_or("梁を確認できません")?;
        let Some(SectionShape::RcBeamRect { b, d, rebar }) =
            model.element_section(elem).and_then(|s| s.shape.as_ref())
        else {
            return Err("矩形RC梁を選択してください");
        };
        if [&rebar.top, &rebar.bottom]
            .iter()
            .any(|v| !(1..=2).contains(&v.len()))
        {
            return Err("上下各一段又は二段の配筋を指定してください");
        }
        let span_mm = sepika_design_jp::rc::rc_member_clear_span(elem, model)
            .map_err(|_| "両端のフェースと内法長さを確認してください")?;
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
        })
    }
}

impl Layer {
    pub(super) fn confinement(self) -> Option<RcUltimateBondConfinement> {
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
    fn demand(&self, model: &Model, id: ElemId) -> Result<RcUltimateBeamThroughBond, &'static str> {
        if self.through == self.cutoff.is_some() {
            return Err("全数通し筋又は二段目の打切りを選択してください");
        }
        let top = self.top.ok_or("引張側を選択してください")?;
        let section = BeamSection::read(model, id, top)?;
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

    pub(super) fn check(
        &self,
        model: &Model,
        id: ElemId,
    ) -> Result<RcUltimateBeamThroughBondCheck, &'static str> {
        self.demand(model, id)?
            .check_member_with_layout(model, id, self.cutoff.as_ref())
    }

    pub(super) fn cutoff_basis(&self) -> String {
        let Some(layout) = &self.cutoff else {
            return String::new();
        };
        let mut text = format!(
            "。一段目全数通し・二段目1段階、検定断面の曲げ {} kN·m、設計用降伏応力度 {} N/mm²",
            self.mz_kn_m, self.fy_mpa
        );
        if let Some(point) = &layout.intersection {
            text.push_str(&format!("。通し筋だけの許容曲げ {} kN·m、交点 i端内法面から {} mm、曲げ {} kN·m、参照資料 {}",
                point.allowable_kn_m,point.position_mm,point.moment_kn_m,point.reference));
        }
        text
    }
}

impl RcBondAdoptions<'_> {
    fn beam_digest(&self, id: ElemId, input: &BeamInput) -> String {
        let section = input
            .top
            .and_then(|top| BeamSection::read(&self.app.core.model, id, top).ok());
        self.digest(id, &(input, section))
    }

    pub(super) fn beam_input(&self, id: ElemId) -> Option<&BeamInput> {
        self.entries(id)?
            .beams
            .iter()
            .find(|r| r.digest == self.beam_digest(id, &r.input))
            .map(|r| &r.input)
    }

    pub(super) fn beam_check(
        &self,
        id: ElemId,
    ) -> Option<Result<RcUltimateBeamThroughBondCheck, &'static str>> {
        Some(self.beam_input(id)?.check(&self.app.core.model, id))
    }

    pub(crate) fn apply_beam_demand(
        &self,
        id: ElemId,
        member: &mut sepika_design_jp::ultimate::MemberDemand,
        cutoffs: &mut HashMap<ElemId, RcBeamCutoffBond>,
    ) {
        if let Some(record) = self.elastic_record(id) {
            member.bond = Some(RcUltimateBondDemand::BeamGroups(record.summary));
            return;
        }
        let Some(input) = self.beam_input(id) else {
            return;
        };
        let Ok(demand) = input.demand(&self.app.core.model, id) else {
            return;
        };
        if let Some(layout) = &input.cutoff {
            cutoffs.insert(
                id,
                RcBeamCutoffBond {
                    section: demand,
                    second_layer: layout.clone(),
                },
            );
        } else {
            member.bond = Some(RcUltimateBondDemand::BeamThroughLayers(demand));
        }
    }
}

#[cfg(any(feature = "gui", test))]
impl App {
    pub(super) fn save_beam_bond(
        &mut self,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        input: BeamInput,
    ) -> Result<(), &'static str> {
        if !self.study_is_main() || !self.core.ultimate_include_bond {
            return Err("本案で大地震時の付着照査を有効にしてください");
        }
        let checks = self.rc_bond_adoptions(dir, sign);
        if matches!(checks.for_member(id), RcBondAdoption::Failed(_)) {
            return Err("同じ条件の付着不適合は上書きできません");
        }
        let check = input.check(&self.core.model, id)?;
        if input.basis.trim().is_empty() {
            return Err("配筋図・応力の確認根拠を入力してください");
        }
        if check.controlling_layer().is_none() && check.cutoff.is_none() {
            return Err("少なくとも一段の最不利面を確認してください");
        }
        let record = BeamRecord {
            digest: checks.beam_digest(id, &input),
            input,
            failed: matches!(check.bond_adoption(), RcBondAdoption::Failed(_)),
        };
        let entries =
            &mut self.core.scoped.rc_bond_records.entry(id).or_default()[brittle_index(dir, sign)];
        entries.beams.retain(|r| r.failed);
        entries
            .elastic
            .retain(|r| matches!(r.summary.bond_adoption(), RcBondAdoption::Failed(_)));
        entries.beams.push(record);
        entries
            .external
            .retain(|r| r.evidence.finding == Some(Finding::Failed));
        self.core.scoped.staleness.unsaved_changes = true;
        Ok(())
    }
}
