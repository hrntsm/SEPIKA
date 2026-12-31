use super::*;

#[derive(Serialize, Deserialize)]
pub(in crate::app) struct Archive {
    input: String,
    pub(in crate::app) sections: Vec<DiagnosticSection>,
    attempts: Vec<(DiagnosticScope, Diagnostic)>,
    #[serde(default)]
    reviews: Vec<Review>,
}

#[derive(Clone, PartialEq, Serialize, Deserialize)]
pub(super) enum ReviewSource {
    Holding(String),
    Gravity(Vec<String>),
    Confirmed {
        adopted_qu: bool,
        run_id: String,
        step: u32,
    },
}

impl App {
    pub(super) fn review_source(
        &self,
        scope: &DiagnosticScope,
        adopted_qu: bool,
    ) -> Option<ReviewSource> {
        let bundle = self.core.scoped.results.as_ref()?;
        match *scope {
            DiagnosticScope::Holding(dir, sign) => {
                let record = bundle
                    .calculation_records
                    .holding
                    .iter()
                    .find(|r| r.direction == dir && r.sign == sign)?;
                record
                    .matches_inputs(self, &bundle.seismic_runs().ok()?)
                    .then(|| ReviewSource::Holding(record.evidence_id.clone()))
            }
            DiagnosticScope::Ultimate(_, _, false) => self
                .ultimate_gravity_sources()
                .ok()?
                .map(|(id, _, _)| {
                    let key = ResultInputKey::Static(StaticCaseKey::User(id));
                    self.require_result_input(key.clone()).ok()?;
                    Some(bundle.run_id(&key).ok()?.to_owned())
                })
                .collect::<Option<Vec<_>>>()
                .map(ReviewSource::Gravity),
            DiagnosticScope::Ultimate(dir, sign, true) => {
                let run = if adopted_qu {
                    self.adopted_qu(dir, sign)?
                } else {
                    self.pushover_for(dir)?
                };
                let point = run.capacity_evaluation.as_ref()?;
                let identity = run.wall_run.as_ref()?;
                (identity.run_id == point.run_id
                    && identity.sign == sign
                    && point.direction == dir
                    && identity.input_generation.as_ref() == Some(&point.input_generation)
                    && identity.input_generation
                        == self.diagnostic_input(&DiagnosticScope::Pushover(dir, sign)))
                .then(|| ReviewSource::Confirmed {
                    adopted_qu,
                    run_id: point.run_id.clone(),
                    step: point.step,
                })
            }
            _ => None,
        }
    }

    fn archive_input(&self) -> String {
        let input = rmp_serde::to_vec_named(&(
            sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION,
            sepika_core::result_contract::DESIGN_CONTRACT_VERSION,
            self.core.model.calculation_model(),
            self.core.analysis_cfg,
            DesignSettings::capture(&self.core),
        ))
        .expect("診断入力の直列化");
        crate::summary::input_generation_hash(&input)
    }

    pub(in crate::app) fn archive_diagnostics(&self) -> Archive {
        Archive {
            input: self.archive_input(),
            sections: self.diagnostic_report(),
            reviews: self.core.scoped.review_diagnostics.clone(),
            attempts: self
                .core
                .scoped
                .diagnostic_attempts
                .iter()
                .filter(|a| {
                    a.generation == self.input_generation()
                        && a.input == self.diagnostic_input(&a.scope)
                })
                .map(|a| (a.scope.clone(), a.diagnostic.clone()))
                .collect(),
        }
    }

    pub(in crate::app) fn restore_diagnostics(&mut self, archive: Archive) {
        if archive.input == self.archive_input() {
            for review in archive.reviews {
                let Some(scope @ (DiagnosticScope::Holding(..) | DiagnosticScope::Ultimate(..))) =
                    review.section.scope.as_ref()
                else {
                    continue;
                };
                let adopted = matches!(
                    review.source,
                    Some(ReviewSource::Confirmed {
                        adopted_qu: true,
                        ..
                    })
                );
                if review.generation == self.input_generation()
                    && review.settings == self.review_settings(scope)
                    && (review.source.is_some() || review.section.status == Status::Failed)
                    && review.source == self.review_source(scope, adopted)
                {
                    self.store_review(review);
                }
            }
            for (scope, d) in archive.attempts {
                self.record_attempt(scope, d);
            }
        }
        self.core.scoped.saved_diagnostics = archive.sections;
        self.core.scoped.diagnostic_revision += 1;
    }
}
