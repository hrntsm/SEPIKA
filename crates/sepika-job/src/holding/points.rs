//! 崩壊時の評価点と層範囲の照合。

use crate::AnalysisSettings;
use sepika_core::{ids::ElemId, model::Model};
use sepika_design_jp::secondary::holding_capacity as design;
use sepika_design_jp::secondary::story_metrics::is_above_ground;
use sepika_solver::nonlinear::pushover::{
    story_response::{EvaluationPoint, EvaluationPurpose},
    PushoverResult, PushoverSign,
};
use sepika_solver::statics::analysis::SeismicDir;

#[derive(Clone, Debug)]
pub struct HoldingCapacitySource {
    pub direction: SeismicDir,
    /// 保有耐力評価に採用した地上階の確定ステップ（下階から上階）。
    pub qu_steps: Vec<Option<u32>>,
    /// Ds 判定の部材応答を採用した確定ステップ。
    pub response_step: Option<u32>,
    pub ds_point: EvaluationPoint,
    pub capacity_point: EvaluationPoint,
    /// Ds 判定に用いた地上階の切断面力。
    pub ds_forces: Vec<sepika_solver::nonlinear::pushover::story_response::StoryForceEvaluation>,
    /// 同じ確定点でRC壁のせん断破壊が支配する層番号（0始まり）。
    pub rc_wall_failure_layers: Vec<usize>,
    pub other_collapse: Option<OtherCollapseConfirmation>,
    /// 保有耐力比較に用いた地上階の切断面力。
    pub capacity_forces:
        Vec<sepika_solver::nonlinear::pushover::story_response::StoryForceEvaluation>,
    pub termination: sepika_solver::nonlinear::pushover::PushoverTermination,
    pub capacity_termination: sepika_solver::nonlinear::pushover::PushoverTermination,
    pub ds_mechanism: sepika_solver::nonlinear::pushover::MechanismType,
    pub ds_conditions: AnalysisSettings,
    pub capacity_conditions: AnalysisSettings,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum OtherCollapseScope {
    Whole,
    Stories(Vec<usize>),
    Local { layer: usize, member: ElemId },
}

impl OtherCollapseScope {
    pub fn includes_layer(&self, layer: usize) -> bool {
        match self {
            Self::Whole => true,
            Self::Stories(indices) => indices.contains(&layer),
            Self::Local { layer: i, .. } => *i == layer,
        }
    }

    pub fn label(&self) -> String {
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
        let above_ground = |index: usize| layers.get(index).is_some_and(is_above_ground);
        let valid = match self {
            Self::Whole => layers.iter().any(is_above_ground),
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
pub struct OtherCollapseConfirmation {
    pub point: EvaluationPoint,
    pub sign: PushoverSign,
    pub scope: OtherCollapseScope,
    pub reference: String,
}

impl OtherCollapseConfirmation {
    pub fn includes_layer(&self, layer: usize) -> bool {
        self.scope.includes_layer(layer)
    }

    pub fn describe(&self) -> String {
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

    pub fn earlier_than(
        &self,
        model: &Model,
        run: &PushoverResult,
        selection: &EvaluationPoint,
        sign: PushoverSign,
        wall_step: u32,
    ) -> Result<Option<&Self>, String> {
        self.validate(model, run, selection, sign)?;
        Ok(
            (self.point.step < wall_step
                || run.has_brittle_break() && self.point.step == wall_step)
                .then_some(self),
        )
    }

    pub fn validate(
        &self,
        model: &Model,
        run: &PushoverResult,
        selection: &EvaluationPoint,
        sign: PushoverSign,
    ) -> Result<(), String> {
        let layers = model.layers();
        if self.reference.trim().is_empty()
            || self.sign != sign
            || self.sign != holding_run_sign(run)
            || self.point.direction != selection.direction
        {
            return Err("別途確認した崩壊の根拠資料または確定ステップの識別が不整合です".into());
        }
        let record = design::confirmed_response(run, &self.point, EvaluationPurpose::Ds)?;
        if !has_horizontal_load(run.steps[self.point.step as usize].load_factor) {
            return Err("別途確認した崩壊には水平加力後の確定ステップを指定してください".into());
        }
        self.scope.validate_layers(&layers)?;
        if run.has_brittle_break() && self.point.step == selection.step {
            let event = crate::brittle::brittle_qu(model, run, self.point.direction)?
                .ok_or("指定部材の初到達時点を確認できません")?;
            if event
                .forces_n
                .iter()
                .any(|(layer, _)| !self.scope.includes_layer(*layer))
                || run.rc_wall_shear_break().is_some_and(|wall| {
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

pub fn has_horizontal_load(load_factor: f64) -> bool {
    load_factor.is_finite() && load_factor > 0.0
}

pub fn holding_run_sign(run: &PushoverResult) -> PushoverSign {
    run.wall_run
        .as_ref()
        .map_or(PushoverSign::Positive, |id| id.sign)
}

pub fn holding_point_at_wall_failure<'a>(
    model: &sepika_core::model::Model,
    run: &PushoverResult,
    point: &'a EvaluationPoint,
    purpose: EvaluationPurpose,
) -> Result<std::borrow::Cow<'a, EvaluationPoint>, String> {
    if let Some(reason) = design::wall_shear_limit_reason(run) {
        return Err(reason);
    }
    if purpose == EvaluationPurpose::HoldingCapacity {
        design::validate_target_qu_step(run, model, point.step)?;
    }
    design::confirmed_response(run, point, purpose)?;
    if run.has_brittle_break() {
        let step = validated_shear_step(model, run, point.direction)?
            .ok_or("指定部材の初到達時点を確認できません")?;
        let mut effective = run.evaluation_point(
            purpose,
            point.direction,
            step,
            "指定RC梁・柱の初回せん断破壊".into(),
        )?;
        effective.use_resisting_forces = point.use_resisting_forces;
        effective.wall_failure_group_d = point.wall_failure_group_d;
        effective.through_bar_bond = point.through_bar_bond;
        effective
            .maximum_ds_layers
            .clone_from(&point.maximum_ds_layers);
        effective.verified_story_capacity = point.verified_story_capacity;
        effective
            .member_capacities_n
            .clone_from(&point.member_capacities_n);
        Ok(std::borrow::Cow::Owned(effective))
    } else if let Some(failure) = run.validated_rc_wall_shear_break(model)? {
        let mut effective = rc_wall_failure_evaluation_point(run, failure, purpose)?;
        if effective.direction != point.direction {
            return Err("壁のせん断破壊時点と目的別評価点の方向が不整合です".into());
        }
        effective.use_resisting_forces = point.use_resisting_forces;
        effective.wall_failure_group_d = point.wall_failure_group_d;
        effective.through_bar_bond = point.through_bar_bond;
        effective
            .maximum_ds_layers
            .clone_from(&point.maximum_ds_layers);
        effective.verified_story_capacity = point.verified_story_capacity;
        effective
            .member_capacities_n
            .clone_from(&point.member_capacities_n);
        Ok(std::borrow::Cow::Owned(effective))
    } else {
        Ok(std::borrow::Cow::Borrowed(point))
    }
}

pub fn validated_shear_step(
    model: &sepika_core::model::Model,
    run: &PushoverResult,
    dir: SeismicDir,
) -> Result<Option<u32>, String> {
    if run.has_brittle_break() {
        let event = crate::brittle::brittle_qu(model, run, dir)?
            .ok_or("指定RC梁・柱の初到達時点がありません")?;
        if let Some(reason) = event.restriction {
            return Err(reason);
        }
        return Ok(Some(event.step));
    }
    Ok(run.validated_rc_wall_shear_break(model)?.map(|w| w.step))
}

pub use sepika_design_jp::secondary::holding_capacity::wall_shear_limit_reason as rc_wall_shear_limit_reason;

pub fn holding_analysis_model(
    model: &sepika_core::model::Model,
) -> std::borrow::Cow<'_, sepika_core::model::Model> {
    sepika_core::wall_expand::with_wall_elements(model)
}

pub fn rc_wall_failure_evaluation_point(
    run: &PushoverResult,
    failure: &sepika_solver::nonlinear::pushover::RcWallShearBreak,
    purpose: EvaluationPurpose,
) -> Result<EvaluationPoint, String> {
    let direction = run
        .confirmed_history
        .as_ref()
        .and_then(|records| records.iter().find(|record| record.step == failure.step))
        .map(|record| record.direction)
        .ok_or("RC耐力壁のせん断破壊時点と確定履歴が不整合です")?;
    run.evaluation_point(
        purpose,
        direction,
        failure.step,
        "RC耐力壁の最初のせん断破壊".into(),
    )
}

/// 層間変形角の終了目標だけが異なる場合に、先行するQu用の確定点を検証する。
pub fn earlier_drift_target(
    model: &Model,
    ds: &PushoverResult,
    qu: &PushoverResult,
    wall_step: u32,
) -> Result<bool, String> {
    let drift_only = |run: &PushoverResult| {
        let target = run.target?;
        target
            .max_disp
            .is_none()
            .then_some(target.max_drift_angle)?
    };
    let Some((qu_angle, ds_angle)) = drift_only(qu).zip(drift_only(ds)) else {
        return Ok(false);
    };
    if qu_angle >= ds_angle || !ds_angle.is_finite() {
        return Ok(false);
    }
    let Some(step) = qu.target_qu_step(model)? else {
        return Ok(false);
    };
    let failure = ds
        .steps
        .get(wall_step as usize)
        .ok_or("壁破壊時の荷重係数がありません")?;
    Ok(qu.steps[step as usize].load_factor < failure.load_factor)
}

pub(super) fn validate_story_records(
    evaluation_model: &Model,
    n_stories: usize,
    points: &[(&EvaluationPoint, &PushoverResult)],
) -> Result<(), String> {
    for &(point, run) in points {
        let record = design::confirmed_response(run, point, point.purpose)?;
        if record.cuts.len() != n_stories {
            return Err("評価点の層数が現在モデルと一致しません".into());
        }
        for cut in &record.cuts {
            let expected: std::collections::HashSet<_> = evaluation_model
                .elements
                .iter()
                .filter(|e| !matches!(e.kind, sepika_core::model::ElementKind::PanelZone))
                .filter(|e| {
                    e.nodes
                        .iter()
                        .filter_map(|n| evaluation_model.nodes.get(n.index()))
                        .any(|n| n.coord[2] > cut.elevation_mm)
                        && e.nodes
                            .iter()
                            .filter_map(|n| evaluation_model.nodes.get(n.index()))
                            .any(|n| n.coord[2] < cut.elevation_mm)
                })
                .map(|e| e.id)
                .collect();
            let recorded: std::collections::HashSet<_> =
                cut.forces.iter().map(|f| f.elem).collect();
            if expected != recorded {
                return Err("層切断面の物理要素履歴がモデルと一致しません".into());
            }
        }
    }
    for elem in evaluation_model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, sepika_core::model::ElementKind::Wall))
    {
        for &(point, run) in points {
            run.wall_response_at(elem.id, point.step)
                .map_err(|reason| format!("壁要素 {:?}: {}", elem.id, reason.description()))?;
        }
    }

    Ok(())
}
