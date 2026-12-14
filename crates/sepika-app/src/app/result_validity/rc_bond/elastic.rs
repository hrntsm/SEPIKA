use super::beam::Layer;
use super::*;
use sepika_design_jp::ultimate::{
    RcBeamBondLayout, RcBeamBondSummary, RcUltimateBondMomentDistribution,
};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(super) struct ElasticInput {
    pub nonyielding: bool,
    pub basis: String,
    pub representative: bool,
    pub yield_mpa: f64,
    pub factor: f64,
    pub distribution: Option<RcUltimateBondMomentDistribution>,
    pub layouts: [[RcBeamBondLayout; 2]; 3],
    pub layers: [[Layer; 2]; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct ElasticRecord {
    pub input: ElasticInput,
    pub summary: RcBeamBondSummary,
    pub details: Vec<String>,
    digest: String,
}

impl RcBondAdoptions<'_> {
    fn elastic_digest(&self, id: ElemId, record: &ElasticRecord) -> String {
        let generation = self.static_generation.get_or_init(|| {
            let core = &self.app.core;
            input_generation_hash(
                &rmp_serde::to_vec_named(&(
                    &core.model.load_cases,
                    &core.model.combinations,
                    core.model.ultimate_gravity_combination,
                ))
                .expect("付着の荷重条件の直列化"),
            )
        });
        self.digest(
            id,
            &(generation, &record.input, record.summary, &record.details),
        )
    }

    pub(super) fn elastic_record(&self, id: ElemId) -> Option<&ElasticRecord> {
        self.entries(id)?
            .elastic
            .iter()
            .find(|r| r.digest == self.elastic_digest(id, r))
    }
}

#[cfg(any(feature = "gui", test))]
impl App {
    pub(super) fn preview_elastic_bond(
        &mut self,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        input: ElasticInput,
    ) -> Result<ElasticRecord, String> {
        use sepika_core::model::LoadCombination;
        use sepika_design_jp::ultimate::{check_rc_beam_bond_groups, RcBeamBondConditions};
        use sepika_solver::statics::analysis::Analysis;

        if !input.nonyielding {
            return Err("この加力方向で曲げ非降伏であることを確認してください".into());
        }
        let distribution = input
            .distribution
            .ok_or("地震時曲げ分布を確認してください")?;
        if !self.begin_analysis_job() {
            return Err(self
                .core
                .scoped
                .last_error
                .clone()
                .unwrap_or_else(|| "解析の準備ができません".into()));
        }
        self.apply_rigid_zones_for_analysis()?;
        let case = self
            .seismic_case_id(dir)
            .ok_or("選択軸の地震荷重ケースがありません")?;
        self.check_seismic_period_for_synced_case(case)?;
        let model = &self.core.model;
        let gravity = model
            .ultimate_gravity_combination
            .and_then(|i| model.combinations.get(i))
            .ok_or("長期架構用組合せを指定してください")?;
        let seismic = model.load_case(case).ok_or("地震荷重を確認できません")?;
        if seismic.nodal.is_empty() && seismic.member.is_empty() {
            return Err("地震荷重ケースに荷重がありません".into());
        }
        let direction = match sign {
            PushoverSign::Positive => 1.,
            PushoverSign::Negative => -1.,
        };
        let horizontal = LoadCombination {
            name: format!("{} {}", seismic.name, sign.label()),
            terms: vec![(case, direction)],
        };
        let analysis = Analysis::prepare(model).map_err(|e| e.to_string())?;
        let long = analysis
            .confirmed_linear_combination(gravity)
            .map_err(|e| e.to_string())?;
        let lateral = analysis
            .confirmed_linear_combination(&horizontal)
            .map_err(|e| e.to_string())?;
        let report = check_rc_beam_bond_groups(
            &long,
            &lateral,
            id,
            &RcBeamBondConditions {
                yield_mpa: input.yield_mpa,
                lateral_factor: input.factor,
                distribution,
                representative: input.representative,
                layouts: input.layouts.clone(),
                planes: input.layers.map(|pair| pair.map(Layer::confinement)),
            },
        )?;
        let mut details = report.details;
        details.insert(
            0,
            format!(
                "長期 {}、水平 {}、n={}、設計用降伏応力度 {} N/mm²、{}、梁本体の軸力と強軸曲げ",
                gravity.name,
                horizontal.name,
                input.factor,
                input.yield_mpa,
                match distribution {
                    RcUltimateBondMomentDistribution::NearAntisymmetric => "逆対称に近い分布",
                    RcUltimateBondMomentDistribution::NearPinnedEnd => "一端ピンに近い分布",
                }
            ),
        );
        let mut record = ElasticRecord {
            input,
            summary: report.summary,
            details,
            digest: String::new(),
        };
        record.digest = self
            .rc_bond_adoptions(dir, sign)
            .elastic_digest(id, &record);
        Ok(record)
    }

    pub(super) fn save_elastic_bond(
        &mut self,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        record: ElasticRecord,
    ) -> Result<(), &'static str> {
        if !self.study_is_main() || !self.core.ultimate_include_bond {
            return Err("本案で大地震時の付着照査を有効にしてください");
        }
        let checks = self.rc_bond_adoptions(dir, sign);
        if matches!(checks.for_member(id), RcBondAdoption::Failed(_)) {
            return Err("同じ条件の付着不適合は上書きできません");
        }
        if record.digest != checks.elastic_digest(id, &record) {
            return Err("試算時から条件が変わりました。再試算してください");
        }
        if record.input.basis.trim().is_empty() {
            return Err("非降伏・配筋・荷重条件の確認根拠を入力してください");
        }
        let entries =
            &mut self.core.scoped.rc_bond_records.entry(id).or_default()[brittle_index(dir, sign)];
        entries.beams.retain(|r| r.failed);
        entries
            .external
            .retain(|r| r.evidence.finding == Some(Finding::Failed));
        entries
            .elastic
            .retain(|r| matches!(r.summary.bond_adoption(), RcBondAdoption::Failed(_)));
        entries.elastic.push(record);
        self.core.scoped.staleness.unsaved_changes = true;
        Ok(())
    }
}
