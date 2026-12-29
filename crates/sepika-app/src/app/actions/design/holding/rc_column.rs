use crate::app::result_validity::ResultInputKey;
use crate::app::App;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_job::holding::points::{holding_point_at_wall_failure, holding_run_sign};
use sepika_job::holding::rc_column::{evaluate_columns, ColumnChecks};
use sepika_solver::nonlinear::pushover::story_response::{EvaluationPoint, EvaluationPurpose};
use sepika_solver::statics::analysis::SeismicDir;

fn same_column_point(a: &EvaluationPoint, b: &EvaluationPoint) -> bool {
    a.step == b.step && a.run_id == b.run_id && a.input_generation == b.input_generation
}

pub(super) fn evaluate_columns_for_direction(
    app: &App,
    evaluation_model: &Model,
    view_dir: SeismicDir,
    adopted_only: bool,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> [ColumnChecks; 2] {
    let model = &app.core.model;
    if !model.sections.iter().any(|section| {
        matches!(
            section.shape,
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        )
    }) {
        return std::array::from_fn(|_| ColumnChecks::default());
    }
    let seismic = crate::summary::checked_seismic_context(app, view_dir);
    let primary = if seismic.drift_error.is_some() {
        None
    } else {
        match view_dir {
            SeismicDir::X => seismic.seismic_x,
            SeismicDir::Y => seismic.seismic_y,
        }
    };
    let source_for = |purpose| {
        let bundle = app.core.scoped.results.as_ref();
        let sign = app.core.analysis_cfg.push_sign;
        let saved = bundle.and_then(|bundle| {
            bundle.holding_evaluations.iter().find(|input| {
                input.point.direction == view_dir
                    && input.point.purpose == purpose
                    && holding_run_sign(&input.run) == sign
            })
        });
        let source = if let Some(saved) = saved {
            app.holding_evaluation_is_current(saved)
                .then_some((&saved.run, &saved.point))
        } else if !adopted_only {
            let key = ResultInputKey::Pushover(view_dir);
            app.require_result_input(key.clone()).ok().and_then(|_| {
                let run = bundle?.pushover_for_dir(view_dir)?;
                if holding_run_sign(run) != sign {
                    return None;
                }
                let point = match purpose {
                    EvaluationPurpose::Ds => run.ds_evaluation.as_ref()?,
                    EvaluationPurpose::HoldingCapacity => run.capacity_evaluation.as_ref()?,
                };
                (point.direction == view_dir
                    && point.input_generation
                        == app.result_input_with_settings(&key, app.core.analysis_cfg))
                .then_some((run, point))
            })
        } else {
            None
        };
        source.map(|(run, point)| (run, point, saved))
    };
    let wall_failure = source_for(EvaluationPurpose::Ds).filter(|(run, _, _)| {
        sepika_job::holding::points::validated_shear_step(evaluation_model, run, view_dir)
            .is_ok_and(|failure| failure.is_some())
    });
    [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity].map(|purpose| {
        let failure_source = wall_failure.filter(|(run, _, saved)| {
            if purpose != EvaluationPurpose::HoldingCapacity {
                return true;
            }
            let Some((_, _, Some(qu))) = source_for(purpose) else {
                return true;
            };
            !app.qu_before_wall_failure(run, *saved, qu)
        });
        let source = failure_source.or_else(|| source_for(purpose));
        source
            .and_then(|(run, selected, saved)| {
                let earlier = app.earlier_other_collapse_for_run(run).ok()?;
                let mut point = if let Some(other) = earlier {
                    std::borrow::Cow::Borrowed(&other.point)
                } else {
                    holding_point_at_wall_failure(evaluation_model, run, selected, selected.purpose)
                        .ok()?
                };
                if point.purpose != purpose {
                    point.to_mut().purpose = purpose;
                }
                if let Some((_, ds, _)) = source_for(EvaluationPurpose::Ds) {
                    point.to_mut().through_bar_bond |= ds.through_bar_bond;
                    point
                        .to_mut()
                        .maximum_ds_layers
                        .clone_from(&ds.maximum_ds_layers);
                }
                let adopted =
                    if purpose == EvaluationPurpose::HoldingCapacity && failure_source.is_some() {
                        source_for(purpose)
                            .and_then(|(_, _, input)| input)
                            .filter(|input| same_column_point(&input.point, &point))
                    } else {
                        saved.filter(|input| {
                            input.point.purpose == purpose
                                && earlier.map_or(input.point.step, |other| other.point.step)
                                    == point.step
                        })
                    };
                let empty = Default::default();
                let mut checks = evaluate_columns(
                    evaluation_model,
                    run,
                    &point,
                    adopted.map(|input| input.column_inputs().unwrap_or(&empty)),
                    saved
                        .map_or(app.core.analysis_cfg, |input| input.conditions)
                        .push_apply_long_term,
                    primary,
                    bond_for,
                )
                .ok()?;
                if adopted_only {
                    for line in &mut checks.details {
                        *line = format!(
                            "全体{:?}方向 run ID {} {line}",
                            point.direction, point.run_id
                        );
                    }
                }
                Some(checks)
            })
            .unwrap_or_default()
    })
}
