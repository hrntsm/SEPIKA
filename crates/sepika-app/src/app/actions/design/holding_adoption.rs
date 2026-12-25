use crate::app::result_validity::{HoldingEvaluationInput, ResultInputKey};
use crate::app::App;
use sepika_job::holding::points::{
    holding_analysis_model, holding_point_at_wall_failure, holding_run_sign,
    rc_wall_failure_evaluation_point, OtherCollapseConfirmation,
};
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
use sepika_solver::nonlinear::pushover::PushoverResult;

impl App {
    pub(crate) fn selected_holding_ds_adoption(&self) -> Option<&HoldingEvaluationInput> {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let bundle = self.core.scoped.results.as_ref()?;
        bundle.holding_evaluations.iter().find(|input| {
            input.point.direction == dir
                && input.point.purpose == EvaluationPurpose::Ds
                && holding_run_sign(&input.run) == sign
        })
    }

    pub fn current_latest_holding_run(&self) -> Result<&PushoverResult, String> {
        let dir = self.core.scoped.pushover_view_dir;
        let key = ResultInputKey::Pushover(dir);
        self.require_result_input(key.clone())?;
        let run = self
            .pushover_for(dir)
            .ok_or("対象方向の増分解析結果がありません")?;
        let identity = run
            .wall_run
            .as_ref()
            .ok_or("増分解析のrunと加力符号が未記録です")?;
        if identity.sign != self.core.analysis_cfg.push_sign
            || identity.input_generation.as_ref() != Some(&self.result_input(&key))
            || run.confirmed_history.as_ref().is_none_or(|history| {
                history.is_empty() || history.iter().any(|record| record.direction != dir)
            })
        {
            return Err("増分解析runの入力・方向・加力符号が現在の指定と一致しません".into());
        }
        Ok(run)
    }

    pub fn current_rc_wall_report_run(&self) -> Option<&PushoverResult> {
        if let Some(input) = self.selected_holding_ds_adoption() {
            self.holding_evaluation_is_current(input)
                .then_some(&input.run)
        } else {
            self.current_latest_holding_run().ok()
        }
    }

    pub fn earlier_other_collapse_for_run(
        &self,
        run: &PushoverResult,
    ) -> Result<Option<&OtherCollapseConfirmation>, String> {
        let Some(identity) = &run.wall_run else {
            return Ok(None);
        };
        let Some(saved) = self.core.scoped.results.as_ref().and_then(|bundle| {
            bundle.holding_evaluations.iter().find(|saved| {
                saved.other_collapse.is_some()
                    && saved.point.purpose == EvaluationPurpose::Ds
                    && saved.point.run_id == identity.run_id
                    && saved.conditions.push_sign == identity.sign
                    && Some(&saved.point.input_generation) == identity.input_generation.as_ref()
                    && self.holding_evaluation_is_current(saved)
            })
        }) else {
            return Ok(None);
        };
        let model = holding_analysis_model(&self.core.model);
        let Some(failure_step) =
            sepika_job::holding::points::validated_shear_step(&model, run, saved.point.direction)?
        else {
            return Ok(None);
        };
        let earlier = saved.earlier_other_collapse(&model, failure_step)?;
        if let Some(other) = earlier {
            sepika_design_jp::secondary::holding_capacity::confirmed_response(
                run,
                &other.point,
                EvaluationPurpose::Ds,
            )
            .map_err(|error| error.reason)?;
        }
        Ok(earlier)
    }

    pub(crate) fn current_rc_wall_failure_run(&self) -> Option<&PushoverResult> {
        let run = self.current_rc_wall_report_run()?;
        run.rc_wall_shear_break()?;
        let model = holding_analysis_model(&self.core.model);
        let failure = run.validated_rc_wall_shear_break(&model).ok()??;
        if let Some(saved) = self.selected_holding_ds_adoption() {
            if saved
                .earlier_other_collapse(&model, failure.step)
                .ok()?
                .is_some()
            {
                return None;
            }
        }
        let point = if let Some(point) = &run.ds_evaluation {
            holding_point_at_wall_failure(&model, run, point, EvaluationPurpose::Ds)
                .ok()?
                .into_owned()
        } else {
            rc_wall_failure_evaluation_point(run, failure, EvaluationPurpose::Ds).ok()?
        };
        if point.direction != self.core.scoped.pushover_view_dir {
            return None;
        }
        run.evaluate_story_layers_for_record(
            run.reference_response(point.direction, point.step).ok()?,
            &failure.layers,
        )
        .ok()?;
        Some(run)
    }

    pub(crate) fn uses_first_collapse_ds(&self) -> bool {
        self.current_rc_wall_report_run().is_some_and(|run| {
            sepika_design_jp::secondary::holding_ds::first_collapse_ds(
                self.core.design_frame,
                run,
                self.earlier_other_collapse_for_run(run)
                    .ok()
                    .flatten()
                    .map(|other| other.point.step),
            )
        })
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    use sepika_solver::nonlinear::pushover::{MechanismType, PushoverTermination};
    use sepika_solver::statics::analysis::SeismicDir;

    include!("../../../../tests/support/holding_adoption_fixtures.rs");

    #[test]
    fn 設計条件の変更は解析履歴を保持し保有耐力の参照だけを解除する() {
        let mut app = ready();
        app.set_wall_structure(app.state().wall_structure);
        assert!(app.core.scoped.holding_capacity_source.is_some());
        app.set_wall_structure(!app.state().wall_structure);
        assert!(app.core.scoped.holding_capacity_source.is_none());
        assert!(app.current_latest_holding_run().is_ok());
    }

    #[test]
    fn reviewing_a_held_result_preserves_the_model_and_the_last_selection() {
        let app = ready();
        let before = app.core.model.clone();
        let selected = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        let step = selected.ds_point.step;
        for _ in 0..2 {
            let report = app.holding_review();
            assert!(report.calculation.is_err());
            assert!(!report.needs_analysis);
            assert!(report.source.is_none());
            assert!(app.core.model.eq_ignoring_dofmap(&before));
            assert_eq!(
                app.core
                    .scoped
                    .holding_capacity_source
                    .as_ref()
                    .unwrap()
                    .ds_point
                    .step,
                step
            );
        }
        let missing = App::default().holding_review();
        assert!(missing.calculation.is_err());
        assert!(missing.needs_analysis);
    }

    #[test]
    fn missing_history_or_incomplete_capacity_step_requires_analysis() {
        let mut app = ready();
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        run.confirmed_history = None;
        assert!(app.holding_review().needs_analysis);
        let mut app = ready();
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let ds_step = run.ds_evaluation.as_ref().unwrap().step;
        let state = run
            .capacity_curve
            .iter_mut()
            .find(|p| p.step != ds_step && p.step > 0)
            .unwrap();
        run.capacity_evaluation.as_mut().unwrap().step = state.step;
        state.story_shear.clear();
        let review = app.holding_review();
        assert!(review.needs_analysis);
        assert!(review.calculation.is_err());
    }

    #[test]
    fn missing_capacity_history_with_a_separate_saved_ds_run_requires_analysis() {
        let mut app = ready();
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap()
            .confirmed_history = None;
        let review = app.holding_review();
        let reason = match review.calculation {
            Err(reason) => reason,
            Ok(_) => panic!("Qu履歴欠落"),
        };
        assert!(reason.contains("confirmed_history_missing"), "{reason}");
        assert!(review.needs_analysis);
    }

    #[test]
    fn public_entry_keeps_run_mixing_rejection_before_adoption_check() {
        let mut app = ready();
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap()
            .ds_evaluation
            .as_mut()
            .unwrap()
            .run_id
            .push_str("other");
        let reason = app.compute_holding_capacity().err().expect("採用条件不足");
        assert!(reason.contains("confirmed_run_mismatch"), "{reason}");
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn all_story_capacity_comparisons_passing_do_not_prove_noncollapse_adoption() {
        let mut app = ready();
        app.core.design_rank_auto = false;
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        for record in run.confirmed_history.as_mut().unwrap() {
            for cut in &mut record.cuts {
                for force in &mut cut.forces {
                    force.force_n *= 1_000_000.0;
                }
                cut.external_n *= 1_000_000.0;
                cut.reference_n *= 1_000_000.0;
                cut.support_n *= 1_000_000.0;
                cut.tolerance_n *= 1_000_000.0;
            }
        }
        let candidate = app
            .compute_unconfirmed_holding_capacity()
            .expect("釣合い済み数値候補")
            .0;
        assert!(!candidate.stories.is_empty());
        assert!(candidate.stories.iter().all(|s| s.ok && s.qu >= s.qun));
        let reason = app.compute_holding_capacity().err().expect("採用条件不足");
        assert!(
            reason.contains("未崩壊の確認済耐力Quは採用保留"),
            "{reason}"
        );
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn termination_classification_and_selection_words_do_not_prove_adoption() {
        let mut app = ready();
        for termination in [
            PushoverTermination::Unknown,
            PushoverTermination::TargetReached,
            PushoverTermination::StepLimit {
                steps: 30,
                load_factor: 0.7,
            },
            PushoverTermination::LambdaCap { lambda: 1.0 },
            PushoverTermination::NonConvergence { load_factor: 1.0 },
            PushoverTermination::TangentSingular { load_factor: 1.0 },
            PushoverTermination::ConcreteCompressionLimit {
                load_factor: 1.0,
                reason: "圧縮強度時ひずみを超過".into(),
            },
        ] {
            for mechanism in [MechanismType::Overall, MechanismType::Partial] {
                let po = app
                    .core
                    .scoped
                    .results
                    .as_mut()
                    .unwrap()
                    .pushover_x
                    .as_mut()
                    .unwrap();
                po.termination = termination.clone();
                let point = po.ds_evaluation.as_ref().unwrap();
                let state = &mut po.confirmed_history.as_mut().unwrap()[point.step as usize];
                for (_, ends) in &mut state.steel_fibers {
                    for end in ends {
                        end.jm = [1.; 2];
                        end.rotation_rad = [0.002, 0.003];
                        end.increment_rad = [0.001, 0.0015];
                    }
                }
                po.hinges = if matches!(mechanism, MechanismType::Overall) {
                    app.core
                        .model
                        .elements
                        .iter()
                        .flat_map(|e| {
                            [0.0, 1.0].map(|pos| sepika_solver::nonlinear::pushover::HingeEvent {
                                step: point.step,
                                elem: e.id,
                                pos,
                                level: sepika_solver::nonlinear::pushover::HingeLevel::Yield,
                                ductility: 1.0,
                            })
                        })
                        .collect()
                } else {
                    vec![]
                };
                let confirmed = po.reference_response(point.direction, point.step).unwrap();
                assert_eq!(
                    std::mem::discriminant(
                        &po.mechanism_for_record(confirmed, &app.core.model).unwrap()
                    ),
                    std::mem::discriminant(&mechanism),
                );
                for point in [&mut po.ds_evaluation, &mut po.capacity_evaluation]
                    .into_iter()
                    .flatten()
                {
                    point.selection_reason =
                        "全条件確認済み、全体崩壊、Qu>=Qun、壁脚拘束、性能確認済み".into();
                }
                let reason = app.compute_holding_capacity().err().expect("採用条件不足");
                if termination == PushoverTermination::TargetReached {
                    assert!(app.holding_review().needs_analysis);
                    assert!(
                        reason.contains("終了目標と変形の確定履歴が不整合"),
                        "{reason}"
                    );
                    continue;
                }
                assert!(
                    reason.contains("全体・部分・局部崩壊形は採用保留"),
                    "{reason}"
                );
                assert!(
                    reason.contains("未崩壊の確認済耐力Quは採用保留"),
                    "{reason}"
                );
            }
        }
    }
}
