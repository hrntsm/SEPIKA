use sepika_core::{ids::ElemId, model::Model};
use sepika_solver::nonlinear::pushover::{
    story_response::{EvaluationPoint, EvaluationPurpose},
    PushoverSign,
};

#[cfg(any(feature = "gui", test))]
use super::holding_analysis_model;
use super::{holding_run_sign, HoldingEvaluationInput};
#[cfg(any(feature = "gui", test))]
use crate::app::App;

#[cfg(feature = "gui")]
mod gui;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::app) enum OtherCollapseScope {
    Whole,
    Stories(Vec<usize>),
    Local { layer: usize, member: ElemId },
}

impl OtherCollapseScope {
    pub(in crate::app) fn includes_layer(&self, layer: usize) -> bool {
        match self {
            Self::Whole => true,
            Self::Stories(indices) => indices.contains(&layer),
            Self::Local { layer: i, .. } => *i == layer,
        }
    }

    fn label(&self) -> String {
        match self {
            Self::Whole => "全体崩壊".into(),
            Self::Stories(indices) => {
                let numbers: Vec<_> = indices
                    .iter()
                    .map(|index| (index + 1).to_string())
                    .collect();
                format!("層{}の部分崩壊", numbers.join("・"))
            }
            Self::Local { layer, member } => {
                format!("層{}の局部崩壊（部材ID {}）", layer + 1, member.0)
            }
        }
    }

    fn validate_layers(&self, layers: &[sepika_core::model::Layer]) -> Result<(), String> {
        let above_ground = |index: usize| {
            layers
                .get(index)
                .is_some_and(crate::summary::is_above_ground)
        };
        let valid = match self {
            Self::Whole => layers.iter().any(crate::summary::is_above_ground),
            Self::Stories(indices) => {
                let mut unique = std::collections::BTreeSet::new();
                !indices.is_empty()
                    && indices
                        .iter()
                        .all(|&index| above_ground(index) && unique.insert(index))
            }
            Self::Local { layer, .. } => above_ground(*layer),
        };
        if !valid {
            return Err(
                "別途確認した崩壊の対象に地上階を指定してください。層の重複は認められません".into(),
            );
        }
        Ok(())
    }
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct OtherCollapseConfirmation {
    pub(crate) point: EvaluationPoint,
    sign: PushoverSign,
    pub(in crate::app) scope: OtherCollapseScope,
    reference: String,
}

impl OtherCollapseConfirmation {
    pub(crate) fn includes_layer(&self, layer: usize) -> bool {
        self.scope.includes_layer(layer)
    }

    pub(crate) fn describe(&self) -> String {
        format!(
            "別途照査で設計者確認した{}、run={}、方向={:?}、加力={:?}、step={}、根拠資料={}",
            self.scope.label(),
            self.point.run_id,
            self.point.direction,
            self.sign,
            self.point.step,
            self.reference
        )
    }

    fn validate(&self, model: &Model, saved: &HoldingEvaluationInput) -> Result<(), String> {
        let layers = model.layers();
        if self.reference.trim().is_empty()
            || self.sign != saved.conditions.push_sign
            || self.sign != holding_run_sign(&saved.run)
            || self.point.direction != saved.point.direction
        {
            return Err("別途確認した崩壊の根拠資料または確定ステップの識別が不整合です".into());
        }
        let record = saved
            .run
            .confirmed_response(&self.point, EvaluationPurpose::Ds)?;
        if !has_horizontal_load(saved.run.steps[self.point.step as usize].load_factor) {
            return Err("別途確認した崩壊には水平加力後の確定ステップを指定してください".into());
        }
        self.scope.validate_layers(&layers)?;
        if saved.run.has_brittle_break() && self.point.step == saved.point.step {
            let event = sepika_job::brittle::brittle_qu(model, &saved.run, self.point.direction)?
                .ok_or("指定部材の初到達時点を確認できません")?;
            if event
                .forces_n
                .iter()
                .any(|(layer, _)| !self.scope.includes_layer(*layer))
                || saved.run.rc_wall_shear_break().is_some_and(|wall| {
                    wall.layers
                        .iter()
                        .any(|layer| !self.scope.includes_layer(*layer))
                })
            {
                return Err(
                    "同時点のせん断破壊が支配する層と確認した崩壊範囲が整合しません".into(),
                );
            }
        }
        if let OtherCollapseScope::Local { layer, member } = self.scope {
            let member_present = record.cuts.iter().any(|cut| {
                cut.layer == layer && cut.forces.iter().any(|force| force.elem == member)
            }) || model.element(member).is_some_and(|elem| {
                let bounds = &layers[layer];
                elem.nodes.iter().all(|node| {
                    model.nodes.get(node.index()).is_some_and(|node| {
                        node.coord[2] >= bounds.bottom_elevation
                            && node.coord[2] <= bounds.top_elevation
                    })
                })
            });
            if !member_present {
                return Err("局部崩壊の部材IDが指定層の解析モデルと一致しません".into());
            }
        }
        Ok(())
    }
}

fn has_horizontal_load(load_factor: f64) -> bool {
    load_factor.is_finite() && load_factor > 0.0
}

impl HoldingEvaluationInput {
    pub(crate) fn earlier_other_collapse(
        &self,
        model: &Model,
        wall_step: u32,
    ) -> Result<Option<&OtherCollapseConfirmation>, String> {
        let Some(other) = &self.other_collapse else {
            return Ok(None);
        };
        other.validate(model, self)?;
        Ok((other.point.step < wall_step
            || self.run.has_brittle_break() && other.point.step == wall_step)
            .then_some(other))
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
            other.validate(&model, saved)?;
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
