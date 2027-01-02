use super::*;
pub fn with_explicit_frame_gravity(
    mut model: sepika_core::model::Model,
) -> sepika_core::model::Model {
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination};
    if model.ultimate_gravity_combination.is_some() {
        return model;
    }
    for kind in [LoadCaseKind::Dead, LoadCaseKind::Live] {
        if !model.load_cases.iter().any(|case| case.kind == kind) {
            let id = LoadCaseId(
                model
                    .load_cases
                    .iter()
                    .map(|case| case.id.0)
                    .max()
                    .map_or(0, |id| id + 1),
            );
            model.load_cases.push(LoadCase {
                origin: Default::default(),
                id,
                name: if kind == LoadCaseKind::Dead {
                    "明示G0"
                } else {
                    "明示P0"
                }
                .into(),
                kind,
                nodal: vec![],
                member: vec![],
            });
        }
    }
    let existing = model.combinations.iter().position(|combo| {
        let kinds: Vec<_> = combo
            .terms
            .iter()
            .filter_map(|(id, _)| {
                model
                    .load_cases
                    .iter()
                    .find(|case| case.id == *id)
                    .map(|case| case.kind)
            })
            .collect();
        kinds.len() == combo.terms.len()
            && kinds.contains(&LoadCaseKind::Dead)
            && kinds.contains(&LoadCaseKind::Live)
            && kinds.iter().all(|kind| {
                matches!(
                    kind,
                    LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::Snow
                )
            })
    });
    let index = existing.unwrap_or_else(|| {
        model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "保存長期架構G+P".into(),
            terms: model
                .load_cases
                .iter()
                .filter(|case| matches!(case.kind, LoadCaseKind::Dead | LoadCaseKind::Live))
                .map(|case| (case.id, 1.0))
                .collect(),
        });
        model.combinations.len() - 1
    });
    model.ultimate_gravity_combination = Some(index);
    model
}

pub fn with_explicit_pushover_gravity(
    mut model: sepika_core::model::Model,
) -> sepika_core::model::Model {
    use sepika_core::model::{LoadCase, LoadCaseKind, DL_CASE_NAME};
    if !model
        .load_cases
        .iter()
        .any(|case| case.name == DL_CASE_NAME)
    {
        let id = LoadCaseId(
            model
                .load_cases
                .iter()
                .map(|case| case.id.0)
                .max()
                .map_or(0, |id| id + 1),
        );
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id,
            name: DL_CASE_NAME.into(),
            kind: LoadCaseKind::Dead,
            nodal: vec![],
            member: vec![],
        });
    }
    with_explicit_frame_gravity(without_panel_zones(model))
}

pub fn select_holding_points(app: &mut App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let dir = app.core.scoped.pushover_view_dir;
    let Some(bundle) = &mut app.core.scoped.results else {
        return;
    };
    for po in [&mut bundle.pushover_x, &mut bundle.pushover_y]
        .into_iter()
        .flatten()
    {
        let Some(step) = po.capacity_curve.last().map(|p| p.step) else {
            continue;
        };
        if let Ok(mut ds) = po.evaluation_point(
            EvaluationPurpose::Ds,
            dir,
            step,
            "テストの明示採用点".into(),
        ) {
            let mut ids: std::collections::BTreeSet<_> =
                po.member_response.iter().map(|r| r.elem).collect();
            if let Some(walls) = &po.wall_history {
                ids.extend(walls.iter().map(|r| r.elem));
            }
            ds.member_capacities_n = ids.into_iter().map(|id| (id, 1_000_000.0)).collect();
            po.ds_evaluation = Some(ds);
            if po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                continue;
            }
            po.capacity_evaluation = po
                .evaluation_point(
                    EvaluationPurpose::HoldingCapacity,
                    dir,
                    step,
                    "テストの明示採用点".into(),
                )
                .ok();
        }
    }
}

pub fn time_history_portal_frame() -> sepika_core::model::Model {
    with_explicit_frame_gravity(without_panel_zones(crate::sample::portal_frame()))
}

pub fn without_panel_zones(mut model: sepika_core::model::Model) -> sepika_core::model::Model {
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model
}

impl App {
    pub fn test_job(
        &self,
        kind: AnalysisJobKind,
        rx: std::sync::mpsc::Receiver<JobResult>,
    ) -> AnalysisJob {
        AnalysisJob {
            reference_source: self.input_reference(),
            kind,
            started: SystemTime::now(),
            input: self.job_input(),
            rx,
        }
    }
}

#[cfg(feature = "test-support")]
impl App {
    pub fn apply_test_result(&mut self, result: JobResult) {
        self.apply_job_result(result);
    }
    pub fn exclude_test_results(
        &mut self,
        excluded: &(Vec<StaticCaseKey>, Vec<sepika_core::ids::LoadCombinationId>),
    ) {
        self.remove_excluded_static_results(excluded);
    }
    pub fn accept_test_wave(&mut self, source: &TimeHistorySource, lumped: bool) {
        self.accept_time_history_reference(source, lumped);
    }
}

#[cfg(feature = "test-support")]
impl ResultsBundle {
    pub fn record_test_input(&mut self, key: ResultInputKey, input: Vec<u8>) {
        self.record_input(key, input);
    }
}
