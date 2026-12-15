use super::*;
use sepika_design_jp::ultimate::{
    RcBeamCutoffBond, RcUltimateBeamThroughBondCheck, RcUltimateBondDemand,
};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct BeamRecord {
    input: BeamInput,
    digest: String,
    pub(super) failed: bool,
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

impl App {
    pub fn save_beam_bond(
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
