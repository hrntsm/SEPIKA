#[cfg(feature = "gui")]
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
#[cfg(feature = "gui")]
use sepika_job::holding::points::has_horizontal_load;
pub(crate) use sepika_job::holding::points::OtherCollapseConfirmation;
#[cfg(any(feature = "gui", test))]
pub(in crate::app) use sepika_job::holding::points::OtherCollapseScope;
#[cfg(any(feature = "gui", test))]
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

#[cfg(any(feature = "gui", test))]
use super::holding_analysis_model;
use super::HoldingEvaluationInput;
#[cfg(any(feature = "gui", test))]
use crate::app::App;

#[cfg(feature = "gui")]
mod gui;

impl HoldingEvaluationInput {
    pub(crate) fn earlier_other_collapse(
        &self,
        model: &Model,
        wall_step: u32,
    ) -> Result<Option<&OtherCollapseConfirmation>, String> {
        let Some(other) = &self.other_collapse else {
            return Ok(None);
        };
        other.earlier_than(
            model,
            &self.run,
            &self.point,
            self.conditions.push_sign,
            wall_step,
        )
    }
}

#[cfg(any(feature = "gui", test))]
impl App {
    pub(in crate::app) fn set_other_collapse(
        &mut self,
        index: usize,
        confirmation: Option<(u32, OtherCollapseScope, String)>,
    ) -> Result<(), String> {
        let saved = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|bundle| bundle.holding_evaluations.get(index))
            .filter(|saved| {
                saved.point.purpose == EvaluationPurpose::Ds
                    && self.holding_evaluation_is_current(saved)
            })
            .ok_or("現在のDs判定用runを保存してください")?;
        let model = holding_analysis_model(&self.core.model);
        let failure_step = super::validated_shear_step(&model, &saved.run, saved.point.direction)?
            .ok_or("同じrunのRC部材せん断破壊時点を確認できません")?;
        let previous_step = saved
            .earlier_other_collapse(&model, failure_step)
            .ok()
            .flatten()
            .map_or(failure_step, |other| other.point.step);
        let confirmed = if let Some((step, scope, reference)) = confirmation {
            let point = saved.run.evaluation_point(
                EvaluationPurpose::Ds,
                saved.point.direction,
                step,
                "別途照査による崩壊形の設計者確認".into(),
            )?;
            let other = OtherCollapseConfirmation {
                point,
                sign: saved.conditions.push_sign,
                scope,
                reference: reference.trim().into(),
            };
            other.validate(&model, &saved.run, &saved.point, saved.conditions.push_sign)?;
            Some(other)
        } else {
            None
        };
        let selected_step = confirmed
            .as_ref()
            .map_or(failure_step, |other| other.point.step.min(failure_step));
        let saved = &mut self
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[index];
        saved.other_collapse = confirmed;
        if previous_step != selected_step {
            saved
                .rc_column_confirmations
                .retain_bond_inputs(previous_step);
        }
        self.core.scoped.staleness.unsaved_changes = true;
        Ok(())
    }
}
