use sepika_core::model::Model;
use sepika_job::holding::points::{
    holding_analysis_model, validated_shear_step, OtherCollapseConfirmation, OtherCollapseScope,
};
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

use super::HoldingEvaluationInput;
use crate::app::App;

pub struct OtherCollapseOptions {
    pub steps: std::ops::RangeInclusive<u32>,
    pub layer_count: usize,
    pub above_ground: Vec<sepika_core::model::Layer>,
}

impl HoldingEvaluationInput {
    /// 別途照査の対象となる確定ステップと地上層を返す。
    pub fn other_collapse_options(
        &self,
        model: &Model,
    ) -> Result<OtherCollapseOptions, &'static str> {
        let model = holding_analysis_model(model);
        let failure = validated_shear_step(&model, &self.run, self.point.direction)
            .ok()
            .flatten()
            .ok_or("同じrunのRC部材せん断破壊時点を確認できません。")?;
        let first = self
            .run
            .steps
            .iter()
            .position(|step| sepika_job::holding::points::has_horizontal_load(step.load_factor))
            .ok_or("水平加力後の確定ステップがありません。")?;
        let layers = model.layers();
        Ok(OtherCollapseOptions {
            steps: first as u32..=failure,
            layer_count: layers.len(),
            above_ground: layers
                .into_iter()
                .filter(sepika_design_jp::secondary::story_metrics::is_above_ground)
                .collect(),
        })
    }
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

impl App {
    /// 現在の加力方向・符号に対応する、別途照査の対象と保存位置を返す。
    pub fn other_collapse_target(&self) -> Option<(usize, &HoldingEvaluationInput)> {
        let scoped = &self.core.scoped;
        scoped
            .results
            .as_ref()?
            .holding_evaluations
            .iter()
            .enumerate()
            .find(|(_, saved)| {
                saved.point.purpose == EvaluationPurpose::Ds
                    && saved.point.direction == scoped.pushover_view_dir
                    && saved.conditions.push_sign == self.core.analysis_cfg.push_sign
                    && (saved.run.rc_wall_shear_break().is_some() || saved.run.has_brittle_break())
                    && self.holding_evaluation_is_current(saved)
            })
    }

    pub fn set_other_collapse(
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
        let failure_step = validated_shear_step(&model, &saved.run, saved.point.direction)?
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
        let dir = saved.point.direction;
        let sign = saved.conditions.push_sign;
        self.holding_input_changed(dir, sign, true);
        Ok(())
    }
}
