use super::{HoldingEvaluationInput, RcColumnLocalDirection, ResultInputKey};
use crate::app::App;
use crate::summary::input_generation_hash;
use sepika_core::ids::ElemId;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_job::holding::points::holding_run_sign;
use sepika_solver::nonlinear::pushover::story_response::{EvaluationPoint, EvaluationPurpose};
use sepika_solver::nonlinear::pushover::{brittle_index, PushoverSign};
use sepika_solver::statics::analysis::SeismicDir;
use serde::{Deserialize, Serialize};
use std::cell::OnceCell;
use std::collections::{BTreeMap, HashMap};

mod beam;
mod elastic;
pub use elastic::{ElasticInput, ElasticRecord};
pub use sepika_design_jp::ultimate::beam_bond_input::{BeamInput, BeamSection, Layer, Plane};
#[cfg(test)]
mod tests;

pub(in crate::app) type RcBondRecords = BTreeMap<ElemId, [RcBondEntries; 4]>;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub(in crate::app) struct RcBondEntries {
    external: Vec<RcBondRecord>,
    beams: Vec<beam::BeamRecord>,
    #[serde(default)]
    elastic: Vec<elastic::ElasticRecord>,
}

pub use sepika_design_jp::ultimate::BondFinding as Finding;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Evidence {
    pub finding: Option<Finding>,
    pub reason: String,
    pub reference: String,
}

impl Evidence {
    pub fn complete(&self) -> bool {
        self.finding.is_some()
            && !self.reason.trim().is_empty()
            && !self.reference.trim().is_empty()
    }

    fn description(&self) -> String {
        format!(
            "{}（{}、参照資料 {}）",
            self.finding.map_or("未確認", Finding::label),
            self.reason,
            self.reference
        )
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(in crate::app) struct RcBondRecord {
    evidence: Evidence,
    digest: String,
}

pub struct RcBondAdoptions<'a> {
    app: &'a App,
    dir: SeismicDir,
    sign: PushoverSign,
    generation: OnceCell<String>,
    static_generation: OnceCell<String>,
    points: [Option<&'a EvaluationPoint>; 2],
    saved: [Option<&'a HoldingEvaluationInput>; 2],
    columns: HashMap<ElemId, RcBondAdoption>,
}

impl RcBondEntries {
    fn has_records(&self) -> bool {
        !self.external.is_empty() || !self.beams.is_empty() || !self.elastic.is_empty()
    }
}

impl App {
    pub(in crate::app) fn has_bond_records(&self, dir: SeismicDir, sign: PushoverSign) -> bool {
        self.core
            .scoped
            .rc_bond_records
            .values()
            .any(|entries| entries[brittle_index(dir, sign)].has_records())
    }

    pub(in crate::app) fn has_beam_inputs(&self, dir: SeismicDir, sign: PushoverSign) -> bool {
        self.core.scoped.rc_bond_records.values().any(|entries| {
            let e = &entries[brittle_index(dir, sign)];
            !e.beams.is_empty() || !e.elastic.is_empty()
        })
    }

    pub(in crate::app) fn bond_settings(&self) -> (f64, bool, bool, bool) {
        (
            self.core.ultimate_upper_factor,
            self.core.ultimate_biaxial_bending,
            self.core.ultimate_biaxial_shear,
            self.core.ultimate_use_pushover,
        )
    }

    pub(crate) fn qu_before_wall_failure(
        &self,
        run: &sepika_solver::nonlinear::pushover::PushoverResult,
        saved_ds: Option<&HoldingEvaluationInput>,
        qu: &HoldingEvaluationInput,
    ) -> bool {
        let Some(wall) = run.rc_wall_shear_break() else {
            return false;
        };
        let Some(ds) = saved_ds.map(|s| &s.point).or(run.ds_evaluation.as_ref()) else {
            return false;
        };
        matches!(self.earlier_other_collapse_for_run(run), Ok(None))
            && self.same_holding_loading(
                ds.direction,
                &ds.input_generation,
                saved_ds.map_or(self.core.analysis_cfg, |s| s.conditions),
                qu.conditions,
            )
            && sepika_job::holding::points::earlier_drift_target(
                &self.core.model,
                run,
                &qu.run,
                wall.step,
            )
            .unwrap_or(false)
    }

    pub fn rc_bond_adoptions(&self, dir: SeismicDir, sign: PushoverSign) -> RcBondAdoptions<'_> {
        let bundle = self.core.scoped.results.as_ref();
        let latest = bundle
            .and_then(|b| b.pushover_for_dir(dir))
            .filter(|run| holding_run_sign(run) == sign);
        let saved_for = |purpose| {
            bundle?
                .holding_evaluations
                .iter()
                .find(|input| {
                    input.point.direction == dir
                        && input.point.purpose == purpose
                        && holding_run_sign(&input.run) == sign
                })
                .filter(|saved| self.holding_evaluation_is_current(saved))
        };
        let ds = saved_for(EvaluationPurpose::Ds).and_then(|saved| {
            let point = self
                .earlier_other_collapse_for_run(&saved.run)
                .ok()?
                .map_or(&saved.point, |other| &other.point);
            Some((saved, point))
        });
        let ds_point = ds
            .map(|(_, point)| point)
            .or_else(|| latest?.ds_evaluation.as_ref());
        let saved_qu = saved_for(EvaluationPurpose::HoldingCapacity);
        let shared = ds
            .map(|(saved, _)| &saved.run)
            .or(latest)
            .filter(|run| run.has_brittle_break() || run.rc_wall_shear_break().is_some())
            .filter(|run| {
                !saved_qu.is_some_and(|qu| self.qu_before_wall_failure(run, ds.map(|(s, _)| s), qu))
            })
            .and(ds_point);
        let qu = saved_qu
            .filter(|saved| {
                shared.is_none_or(|point| {
                    saved.point.run_id == point.run_id
                        && saved.point.step == point.step
                        && saved.point.input_generation == point.input_generation
                })
            })
            .map(|saved| (saved, &saved.point));
        let qu_point = shared
            .or_else(|| qu.map(|(_, point)| point))
            .or_else(|| latest?.capacity_evaluation.as_ref());
        let empty = Default::default();
        RcBondAdoptions {
            app: self,
            dir,
            sign,
            generation: OnceCell::new(),
            static_generation: OnceCell::new(),
            points: [ds_point, qu_point],
            saved: [ds, qu].map(|source| source.map(|(saved, _)| saved)),
            columns: sepika_job::holding::rc_column::rc_column_bond_checks(
                &self.core.model,
                [ds, qu].map(|source| {
                    let (saved, point) = source?;
                    Some((&saved.run, point, saved.column_inputs().unwrap_or(&empty)))
                }),
            ),
        }
    }

    pub fn bond_members(&self) -> impl Iterator<Item = (ElemId, &str)> {
        let model = &self.core.model;
        model.elements.iter().filter_map(|elem| {
            let sec = model.element_section(elem)?;
            matches!(
                sec.shape,
                Some(
                    SectionShape::RcBeamRect { .. }
                        | SectionShape::RcColumnRect { .. }
                        | SectionShape::RcColumnCircle { .. }
                )
            )
            .then_some((elem.id, sec.name.as_str()))
        })
    }

    pub(crate) fn rc_bond_report(&self) -> Vec<String> {
        let mut rows = Vec::new();
        if self.bond_members().next().is_none() {
            return rows;
        }
        for dir in [SeismicDir::X, SeismicDir::Y] {
            for sign in [PushoverSign::Positive, PushoverSign::Negative] {
                let checks = self.rc_bond_adoptions(dir, sign);
                for (id, name) in self.bond_members() {
                    rows.push(format!(
                        "部材 ID {} {} {dir:?}軸 {}　{}",
                        id.0,
                        name,
                        sign.label(),
                        checks.description(id)
                    ));
                }
            }
        }
        rows
    }
}

impl RcBondAdoptions<'_> {
    fn generation(&self) -> &str {
        self.generation.get_or_init(|| {
            let core = &self.app.core;
            let mut cfg = core.analysis_cfg;
            cfg.push_sign = self.sign;
            let input = self
                .app
                .result_input_with_settings(&ResultInputKey::Pushover(self.dir), cfg);
            let points = self
                .points
                .map(|point| point.map(|p| (&p.run_id, p.direction, p.step, &p.input_generation)));
            let (factor, bending, shear, push) = self.app.bond_settings();
            // 照査の無効化や手動の部材種別指定で、確定した不適合を失効させない。
            input_generation_hash(
                &rmp_serde::to_vec_named(&(
                    input_generation_hash(&input),
                    points,
                    factor,
                    bending,
                    shear,
                    push,
                ))
                .expect("付着の計算条件の直列化"),
            )
        })
    }

    pub fn digest(&self, id: ElemId, evidence: &impl Serialize) -> String {
        let model = &self.app.core.model;
        let ends = model
            .member_end_sections(id)
            .map(|end| end.and_then(|id| model.section(id)));
        let confirmations = self.saved.map(|saved| {
            [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z]
                .map(|axis| saved?.rc_column_confirmation(id, axis)?.bond_conditions())
        });
        input_generation_hash(
            &rmp_serde::to_vec_named(&(
                self.generation(),
                id,
                ends,
                model.rc_column_cutoff_lengths(id),
                model.rc_girder_cutoff_lengths(id),
                self.dir,
                self.sign,
                confirmations,
                evidence,
            ))
            .expect("付着照査の根拠の直列化"),
        )
    }

    fn entries(&self, id: ElemId) -> Option<&RcBondEntries> {
        self.app
            .core
            .scoped
            .rc_bond_records
            .get(&id)
            .map(|records| &records[brittle_index(self.dir, self.sign)])
    }

    pub fn current(&self, id: ElemId) -> Option<&Evidence> {
        self.entries(id)?
            .external
            .iter()
            .filter(|record| {
                record.evidence.complete() && record.digest == self.digest(id, &record.evidence)
            })
            .map(|record| &record.evidence)
            .max_by_key(|e| e.finding.map(Finding::priority))
    }

    pub fn for_member(&self, id: ElemId) -> RcBondAdoption {
        let beam = self
            .beam_input(id)
            .map(|input| input.check(&self.app.core.model, id));
        RcBondAdoption::decide_design(
            self.columns.get(&id).cloned(),
            beam,
            self.elastic_record(id).map(|r| r.summary),
            self.current(id)
                .and_then(|e| Some((e.finding?, e.description()))),
            self.app.core.ultimate_include_bond,
            self.entries(id).is_some_and(RcBondEntries::has_records),
        )
    }

    pub fn description(&self, id: ElemId) -> String {
        let mut text = match self.for_member(id) {
            RcBondAdoption::Confirmed => format!(
                "付着による制約なし　{}",
                self.current(id).map_or_else(
                    || if self.elastic_record(id).is_some() {
                        "非降伏梁の主筋別付着照査に適合".into()
                    } else if self.beam_input(id).is_some() {
                        "梁の段別付着照査に適合".into()
                    } else {
                        "柱の段別付着照査に適合".into()
                    },
                    Evidence::description
                )
            ),
            RcBondAdoption::Failed(reason) => {
                format!("付着不適合・設計上FD、破壊時点未確認のためQu採用保留（{reason}）")
            }
            RcBondAdoption::Pending(reason) => {
                format!("付着未確認・部材種別とQu採用保留（{reason}）")
            }
        };
        if let Some(input) = self.beam_input(id) {
            let result = input
                .check(&self.app.core.model, id)
                .map_or_else(str::to_owned, |check| check.detail());
            text.push_str(&format!("。梁の段別付着（{}）　{result}", input.basis));
            text.push_str(&input.cutoff_basis());
        }
        if let Some(record) = self.elastic_record(id) {
            text.push_str(&format!(
                "。非降伏梁の主筋別付着（{}）　{}",
                record.input.basis,
                record.details.join("。")
            ));
        }
        text
    }

    fn record(&self, id: ElemId, evidence: Evidence) -> Option<RcBondRecord> {
        if !evidence.complete() || matches!(self.for_member(id), RcBondAdoption::Failed(_)) {
            return None;
        }
        Some(RcBondRecord {
            digest: self.digest(id, &evidence),
            evidence,
        })
    }
}

impl App {
    /// 別途照査・省略根拠を記録する。確定済みの不適合は上書きできない。
    pub fn save_bond_evidence(
        &mut self,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        evidence: Evidence,
    ) -> Result<(), &'static str> {
        if !self.core.ultimate_include_bond {
            return Err("大地震時の付着照査を有効にしてください");
        }
        if !self.bond_members().any(|(elem, _)| elem == id) {
            return Err("付着照査の対象部材を選択してください");
        }
        let record = self
            .rc_bond_adoptions(dir, sign)
            .record(id, evidence)
            .ok_or("照査根拠が未入力か、同じ条件で不適合が確定しています")?;
        self.save_bond_record(id, dir, sign, record);
        Ok(())
    }

    fn save_bond_record(
        &mut self,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        record: RcBondRecord,
    ) {
        let records = &mut self.core.scoped.rc_bond_records.entry(id).or_default()
            [brittle_index(dir, sign)]
        .external;
        // 以前の配筋・条件に戻したとき、当時の確定NGを別条件の記録で上書きしない。
        records.retain(|r| r.evidence.finding == Some(Finding::Failed));
        records.push(record);
        self.holding_input_changed(dir, sign, true);
    }
}

impl RcBondAdoptions<'_> {
    pub fn app(&self) -> &App {
        self.app
    }
    pub fn dir(&self) -> SeismicDir {
        self.dir
    }
    pub fn sign(&self) -> PushoverSign {
        self.sign
    }
}
