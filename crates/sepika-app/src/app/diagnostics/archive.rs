use super::*;

#[derive(Serialize, Deserialize)]
pub(in crate::app) struct Archive {
    input: String,
    pub(in crate::app) sections: Vec<DiagnosticSection>,
    attempts: Vec<(DiagnosticScope, Diagnostic)>,
}

impl App {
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
            for (scope, d) in archive.attempts {
                self.record_attempt(scope, d);
            }
        }
        self.core.scoped.saved_diagnostics = archive.sections;
        self.core.scoped.diagnostic_revision += 1;
    }
}
