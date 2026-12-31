//! 増分解析の「1 ステップ確定時の記録」を 1 か所へ集める。
//!
//! 確定ステップの記録はどのフェーズでも同一とし、終了目標の判定は呼び出し側が行う。
use super::ductility::{compute_ductility_refs, update_ductility, DuctilityRef, DuctilityTracker};
use super::hinge::{compute_hinge_thresholds, track_hinges, HingeThreshold};
use super::member_response::record_member_step;
use super::rc_beam_shear::{axial_residual_tolerance_n, zero_axial_residual_issue};
use super::response::{compute_story_drift, get_roof_disp, max_story_drift_angle};
use super::shear_yield::{
    record_member_shear, record_shear_diagnostic, track_shear_yield, ShearThreshold,
};
use super::steel_limits::SteelLimitCheck;
use super::types::{
    CapacityPoint, DuctilityMethod, HingeEvent, MemberShearDiagnostic, MemberStepState,
    PushoverStep, ShearYieldEvent, SteelLimitRecord,
};
use crate::statics::analysis::SeismicDir;
use sepika_core::dof::DofMap;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_element::behavior::ElementBehavior;
use sepika_element::factory::beam_reference;
use std::collections::HashSet;

/// 終了目標の判定に使う確定ステップの応答。
pub(super) struct RecordedStep {
    /// 頂部変位 [mm]（加力方向成分）。
    pub(super) roof: f64,
    /// 全層の最大層間変形角 [rad]。
    pub(super) drift_angle: f64,
}

/// 確定ステップの記録先と、記録に要る追跡状態をまとめて持つ。
///
/// 蓄積したものは解析の最後に [`StepRecorder::finish`] で受け取る。
pub(super) struct StepRecorder<'a> {
    fixed_dofs: std::sync::Arc<[[bool; 6]]>,
    /// 加力方向（ベースシア・層せん断・層間変位の射影に使う）。
    dir: SeismicDir,
    /// 各層の階高 [mm]（層間変形角の分母）。
    heights: &'a [f64],
    /// 部材ごとの曲げヒンジ発生モーメント閾値。
    pub(super) hinge_thresholds: Vec<[HingeThreshold; 2]>,
    /// 部材ごとのせん断降伏耐力 Qy。
    shear_thresholds: Vec<ShearThreshold>,
    /// 部材ごとの塑性率基点。
    ductility_refs: Vec<DuctilityRef>,
    /// 塑性率の定義（基点曲率の取り方）。
    ductility_method: DuctilityMethod,
    /// 部材ごとの塑性率トラッカー（最大応答曲率を保持する）。
    ductility_trackers: Vec<[DuctilityTracker; 2]>,
    capacity_curve: Vec<CapacityPoint>,
    steps: Vec<PushoverStep>,
    hinges: Vec<HingeEvent>,
    shear_yields: Vec<ShearYieldEvent>,
    shear_diagnostics: Vec<MemberShearDiagnostic>,
    steel_limit_checks: Vec<SteelLimitRecord>,
    pub(super) zero_axial_shear_beams: HashSet<ElemId>,
    pub(super) beam_faces: Vec<super::rc_beam_faces::BeamFaces>,
    beam_references: Vec<(usize, beam_reference::Reference)>,
    member_history_steps: Vec<Vec<MemberStepState>>,
    wall_history: Vec<super::wall_response::WallStepResponse>,
    pub(super) run: super::wall_response::WallRunIdentity,
    pub(super) reference_external: Vec<f64>,
    pub(super) constant_external: Vec<f64>,
    pub(super) physical_loads: super::loads::PhysicalPushoverLoads,
    confirmed_history: Vec<super::story_response::ConfirmedStepResponse>,
}

/// 解析終了時に [`StepRecorder`] から取り出す蓄積結果。
pub(super) struct RecordedSteps {
    pub(super) capacity_curve: Vec<CapacityPoint>,
    pub(super) steps: Vec<PushoverStep>,
    pub(super) hinges: Vec<HingeEvent>,
    pub(super) shear_yields: Vec<ShearYieldEvent>,
    pub(super) shear_diagnostics: Vec<MemberShearDiagnostic>,
    pub(super) steel_limit_checks: Vec<SteelLimitRecord>,
    pub(super) member_history_steps: Vec<Vec<MemberStepState>>,
    pub(super) wall_history: Vec<super::wall_response::WallStepResponse>,
    pub(super) run: super::wall_response::WallRunIdentity,
    pub(super) confirmed_history: Vec<super::story_response::ConfirmedStepResponse>,
}

impl<'a> StepRecorder<'a> {
    pub(super) fn minimum_stiffness_ratio(&self, initial_drifts: &[f64]) -> Option<(usize, f64)> {
        let (end, earlier) = self.steps.split_last()?;
        let start = earlier.last();
        let dl = end.load_factor - start.map_or(0.0, |s| s.load_factor);
        // Ai分布一定のため、層せん断力の基準値は初期剛性との比で相殺する。
        initial_drifts
            .iter()
            .zip(&end.story_drifts)
            .enumerate()
            .filter_map(|(i, (&d0, &d))| {
                let delta = d - start.map_or(0.0, |s| s.story_drifts[i]);
                let ratio = (dl * d0 / delta).abs();
                (d0 != 0.0 && delta != 0.0 && ratio.is_finite()).then_some((i, ratio))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    pub(super) fn exceeds_target(
        &self,
        model: &Model,
        dofmap: &DofMap,
        trial: &[f64],
        target: super::PushoverTarget,
    ) -> bool {
        let roof = self.run.sign.factor() * get_roof_disp(trial, model, dofmap, self.dir);
        let drifts = compute_story_drift(model, dofmap, trial, self.dir);
        target.exceeded(roof, max_story_drift_angle(&drifts, self.heights))
    }

    pub(super) fn next_step(&self) -> u32 {
        self.confirmed_history.len() as u32
    }
    pub(super) fn new(
        model: &Model,
        dofmap: &DofMap,
        dir: SeismicDir,
        heights: &'a [f64],
        ductility_method: DuctilityMethod,
        shear_thresholds: Vec<ShearThreshold>,
        physical_loads: super::loads::PhysicalPushoverLoads,
    ) -> Self {
        let run = super::wall_response::WallRunIdentity::new();
        let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
        let beam_references = model
            .elements
            .iter()
            .enumerate()
            .filter(|(_, e)| beam_reference::applies(model, e))
            .map(|(index, e)| {
                (
                    index,
                    beam_reference::Reference::prepare(model, e, &adjacency),
                )
            })
            .collect();
        Self {
            dir,
            heights,
            hinge_thresholds: compute_hinge_thresholds(model),
            shear_thresholds,
            ductility_refs: compute_ductility_refs(model),
            ductility_method,
            ductility_trackers: vec![[DuctilityTracker::default(); 2]; model.elements.len()],
            capacity_curve: Vec::new(),
            steps: Vec::new(),
            hinges: Vec::new(),
            shear_yields: Vec::new(),
            shear_diagnostics: Vec::new(),
            steel_limit_checks: Vec::new(),
            zero_axial_shear_beams: HashSet::new(),
            beam_faces: Vec::new(),
            beam_references,
            member_history_steps: Vec::new(),
            wall_history: Vec::new(),
            run,
            reference_external: vec![],
            constant_external: vec![],
            physical_loads,
            fixed_dofs: super::physical_response::fixed_dofs(model, dofmap),
            confirmed_history: vec![],
        }
    }

    pub(super) fn last_members(&self) -> &[super::PushoverMemberResponse] {
        &self
            .confirmed_history
            .last()
            .expect("初期載荷の確定応答")
            .members
    }

    pub(super) fn trial_members(
        &self,
        lambda: f64,
        model: &Model,
        dofmap: &DofMap,
        behaviors: &[Box<dyn ElementBehavior>],
        disp: &[f64],
    ) -> Result<Vec<super::PushoverMemberResponse>, String> {
        let responses = super::geom::member_recording_responses(model, behaviors)?;
        Ok(super::member_response::compute_member_response(
            model,
            dofmap,
            behaviors,
            disp,
            self.dir,
            &responses,
            (
                &self.physical_loads.case_at(lambda),
                self.force_scale(dofmap, lambda),
                self.physical_loads.gravity.nodal.is_empty()
                    && self.physical_loads.gravity.member.is_empty(),
            ),
        )?
        .0)
    }

    pub(super) fn trial_cuts(
        &self,
        load_factor: f64,
        model: &Model,
        dofmap: &DofMap,
        behaviors: &[Box<dyn ElementBehavior>],
        trial_disp: &[f64],
    ) -> Result<Vec<super::story_response::StoryCut>, String> {
        let responses = super::geom::member_recording_responses(model, behaviors)?;
        let physical = self.physical_step(
            load_factor,
            model,
            dofmap,
            behaviors,
            trial_disp,
            &responses,
        )?;
        self.story_cuts(load_factor, model, dofmap, behaviors, &responses, &physical)
    }

    fn physical_step(
        &self,
        load_factor: f64,
        model: &Model,
        dofmap: &DofMap,
        behaviors: &[Box<dyn ElementBehavior>],
        displacement: &[f64],
        responses: &[Option<sepika_element::behavior::LoadedFrameResponse>],
    ) -> Result<super::physical_response::PhysicalStep, String> {
        super::physical_response::PhysicalStep::recover(
            model,
            dofmap,
            self.fixed_dofs.clone(),
            behaviors,
            responses,
            displacement,
            self.physical_loads.case_at(load_factor),
            self.physical_loads.reference.clone(),
        )
    }

    fn story_cuts(
        &self,
        load_factor: f64,
        model: &Model,
        dofmap: &DofMap,
        behaviors: &[Box<dyn ElementBehavior>],
        responses: &[Option<sepika_element::behavior::LoadedFrameResponse>],
        physical: &super::physical_response::PhysicalStep,
    ) -> Result<Vec<super::story_response::StoryCut>, String> {
        let mut cuts = super::story_response::record_cuts_with_responses(
            model, dofmap, behaviors, self.dir, responses, physical,
        );
        let force_scale = self.force_scale(dofmap, load_factor);
        let d = self.dir.horizontal_index();
        for cut in &mut cuts {
            cut.reference_n = super::physical_response::load_above(
                model,
                &physical.reference,
                cut.elevation_mm,
                d,
            )?;
            cut.support_n = -physical.support_above(model, cut.elevation_mm, d);
            cut.external_n =
                super::physical_response::load_above(model, &physical.source, cut.elevation_mm, d)?
                    - cut.support_n;
            cut.tolerance_n = crate::common::newton::STATIC_NEWTON.tol
                * force_scale
                * (model.nodes.len() as f64).sqrt();
        }
        Ok(cuts)
    }

    fn force_scale(&self, dofmap: &DofMap, load_factor: f64) -> f64 {
        let external: Vec<_> = (0..dofmap.n_active())
            .map(|a| {
                self.reference_external.get(a).copied().unwrap_or(0.) * load_factor
                    + self.constant_external.get(a).copied().unwrap_or(0.)
            })
            .collect();
        crate::common::newton::l2_norm(&external).max(1.0)
    }

    /// 確定したステップを 1 つ記録する。
    ///
    /// `load_factor` は参照外力ベクトル q に対する倍率で、呼び出し側が決めて渡す。
    /// 性能曲線は同じ確定状態の物理材端力と支持反力から回復する。
    pub(super) fn record(
        &mut self,
        load_factor: f64,
        model: &Model,
        dofmap: &DofMap,
        behaviors: &[Box<dyn ElementBehavior>],
        total_disp: &[f64],
    ) -> Result<RecordedStep, String> {
        let step = self.confirmed_history.len() as u32;
        let responses = super::geom::member_recording_responses(model, behaviors)?;
        let mut member_step = record_member_step(model, dofmap, behaviors, total_disp, &responses)
            .map_err(|error| format!("増分解析・部材履歴 step={step}: {error}"))?;
        let physical = self.physical_step(
            load_factor,
            model,
            dofmap,
            behaviors,
            total_disp,
            &responses,
        )?;
        let capacity = physical.capacity_forces(model, dofmap, self.dir)?;
        let roof = get_roof_disp(total_disp, model, dofmap, self.dir);
        let base_shear = capacity.base;
        let story_drift = compute_story_drift(model, dofmap, total_disp, self.dir);
        let drift_angle = max_story_drift_angle(&story_drift, self.heights);

        let cuts = self.story_cuts(load_factor, model, dofmap, behaviors, &responses, &physical)?;
        let force_scale = self.force_scale(dofmap, load_factor);

        self.capacity_curve.push(CapacityPoint {
            step,
            roof_disp: roof,
            base_shear,
            story_shear: capacity.story,
            story_drift: story_drift.clone(),
        });
        self.steps.push(PushoverStep {
            load_factor,
            top_disp: roof,
            base_shear,
            story_drifts: story_drift,
            floor_disp: model
                .stories
                .iter()
                .map(|story| {
                    super::response::story_reference_node(model, story).map_or([0.0; 3], |node| {
                        std::array::from_fn(|i| {
                            let global = node.index() * 6 + [0, 1, 5][i];
                            dofmap
                                .active(global)
                                .and_then(|a| total_disp.get(a as usize).copied())
                                .unwrap_or(0.0)
                        })
                    })
                })
                .collect(),
        });
        let states = update_ductility(
            behaviors,
            &mut self.ductility_trackers,
            &self.ductility_refs,
            self.ductility_method,
        );
        let mut steel_fibers = track_hinges(
            model,
            behaviors,
            &responses,
            &self.hinge_thresholds,
            &states,
            step,
            &mut self.hinges,
        );
        for (i, (id, ends)) in steel_fibers.iter_mut().enumerate() {
            if let Some((_, prior)) = self
                .confirmed_history
                .last()
                .and_then(|s| s.steel_fibers.get(i))
                .filter(|(old, _)| old == id)
            {
                for (end, old) in ends.iter_mut().zip(prior) {
                    end.increment_rad =
                        [0, 1].map(|axis| end.rotation_rad[axis] - old.rotation_rad[axis]);
                }
            } else {
                for end in ends {
                    end.increment_rad = if load_factor == 0. {
                        [0.; 2]
                    } else {
                        end.rotation_rad
                    };
                }
            }
        }
        track_shear_yield(
            model,
            behaviors,
            &responses,
            &self.shear_thresholds,
            step,
            &mut self.shear_yields,
        )?;
        let axial_tolerance_n = axial_residual_tolerance_n(force_scale);
        let mut rc_tension_columns = Vec::new();
        for (elem, behavior) in model.elements.iter().zip(behaviors) {
            let Some(status) = behavior.member_shear_status() else {
                continue;
            };
            if status.rc_column_tension {
                rc_tension_columns.push(elem.id);
            }
            if self.zero_axial_shear_beams.contains(&elem.id) && status.is_rc {
                let response = responses.get(elem.id.index()).and_then(Option::as_ref);
                if let Some(reason) = zero_axial_residual_issue(response, axial_tolerance_n) {
                    record_shear_diagnostic(
                        &mut self.shear_diagnostics,
                        elem.id,
                        step,
                        None,
                        true,
                        &reason,
                    );
                }
            }
        }
        record_member_shear(
            model,
            behaviors,
            step,
            &mut self.shear_yields,
            &mut self.shear_diagnostics,
        );
        for beam in &mut self.beam_faces {
            beam.record(step, &responses, &mut member_step);
        }
        for (index, reference) in &self.beam_references {
            member_step[*index].beam_reference = responses[*index]
                .as_ref()
                .and_then(|r| reference.check(&r.section));
        }
        self.member_history_steps.push(member_step);
        self.wall_history
            .extend(super::wall_response::record_wall_step(
                model, dofmap, behaviors, total_disp, self.dir, step,
            ));
        let (mut members, rc_column_force_profiles) =
            super::member_response::compute_member_response(
                model,
                dofmap,
                behaviors,
                total_disp,
                self.dir,
                &responses,
                (
                    &physical.source,
                    force_scale,
                    self.physical_loads.gravity.nodal.is_empty()
                        && self.physical_loads.gravity.member.is_empty(),
                ),
            )?;
        if step != 0 {
            let preceding = self
                .confirmed_history
                .last()
                .filter(|previous| previous.step + 1 == step);
            for (index, current) in members.iter_mut().enumerate() {
                if let Some(actions) = &mut current.rc_column_actions {
                    let prior = preceding
                        .and_then(|previous| previous.members.get(index))
                        .filter(|member| member.elem == current.elem)
                        .and_then(|member| member.rc_column_actions)
                        .filter(|prior| prior.face_positions_mm == actions.face_positions_mm);
                    actions.path_min_axial_n = prior
                        .and_then(|prior| prior.path_min_axial_n)
                        .map(|min| min.min(actions.axial_range_n[0]));
                    actions.path_max_axial_n = prior
                        .and_then(|prior| prior.path_max_axial_n)
                        .map(|max| max.max(actions.axial_range_n[1]));
                    actions.path_directions = actions
                        .path_directions
                        .zip(prior.and_then(|prior| prior.path_directions))
                        .map(|(current, prior)| current.combined(prior));
                }
            }
        }
        self.confirmed_history
            .push(super::story_response::ConfirmedStepResponse {
                run_id: self.run.run_id.clone(),
                input_sha256: None,
                direction: self.dir,
                sign: self.run.sign,
                step,
                members,
                steel_fibers,
                roof_panels: behaviors
                    .iter()
                    .filter_map(|b| b.roof_panel_response())
                    .collect(),
                rc_tension_columns,
                rc_column_force_profiles,
                rc_wall_faces: None,
                cuts,
            });
        Ok(RecordedStep { roof, drift_angle })
    }

    pub(super) fn record_steel_checks(&mut self, checks: Vec<SteelLimitCheck>) {
        let step = (self.confirmed_history.len() - 1) as u32;
        self.steel_limit_checks.extend(
            checks
                .into_iter()
                .map(|check| SteelLimitRecord { step, check }),
        );
    }

    pub(super) fn rc_wall_shear_step(
        &mut self,
        checks: Vec<super::rc_wall_shear::RcWallShearCheck>,
        faces: super::rc_wall_shear::RcWallSideColumnFaces,
    ) -> super::rc_wall_shear::RcWallShearStep {
        let step = self
            .confirmed_history
            .last_mut()
            .expect("確定ステップ記録済み");
        step.rc_wall_faces = Some(faces);
        super::rc_wall_shear::RcWallShearStep {
            run_id: step.run_id.clone(),
            input_sha256: step.input_sha256,
            direction: step.direction,
            sign: step.sign,
            step: step.step,
            checks,
        }
    }

    /// 1 ステップも確定していないか。
    pub(super) fn is_empty(&self) -> bool {
        self.confirmed_history.is_empty()
    }

    /// 性能曲線上の最大ベースシア [N]。目的別の採用層耐力とは区別する。
    pub(super) fn qu(&self) -> f64 {
        self.capacity_curve
            .iter()
            .map(|c| c.base_shear * self.run.sign.factor())
            .fold(0.0_f64, f64::max)
    }

    /// これまでに記録したヒンジ発生イベント（崩壊機構の判定に使う）。
    pub(super) fn hinges(&self) -> &[HingeEvent] {
        &self.hinges
    }

    /// これまでに記録したせん断降伏イベント。
    pub(super) fn shear_yields(&self) -> &[ShearYieldEvent] {
        &self.shear_yields
    }

    pub(super) fn finish(self) -> RecordedSteps {
        RecordedSteps {
            capacity_curve: self.capacity_curve,
            steps: self.steps,
            hinges: self.hinges,
            shear_yields: self.shear_yields,
            shear_diagnostics: self.shear_diagnostics,
            steel_limit_checks: self.steel_limit_checks,
            member_history_steps: self.member_history_steps,
            wall_history: self.wall_history,
            run: self.run,
            confirmed_history: self.confirmed_history,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    #[test]
    fn unrecordable_member_step_preserves_preceding_confirmed_history() {
        let model = super::super::tests::single_column_model(235.0, 80_000.0);
        let map = DofMap::build(&model);
        let heights = super::super::response::story_heights(&model);
        let mut recorder = StepRecorder::new(
            &model,
            &map,
            SeismicDir::X,
            &heights,
            DuctilityMethod::default(),
            crate::nonlinear::pushover::shear_yield::build_shear_yield_thresholds(&model),
            super::super::loads::PhysicalPushoverLoads::empty(),
        );
        let behaviors: Vec<_> = model
            .elements
            .iter()
            .map(|elem| sepika_element::factory::build_behavior(elem, &model))
            .collect();
        let mut disp = vec![0.0; map.n_active()];
        recorder
            .record(0.0, &model, &map, &behaviors, &disp)
            .unwrap();
        disp[map.active(6).unwrap() as usize] = 1e45;
        let error = recorder
            .record(1.0, &model, &map, &behaviors, &disp)
            .err()
            .unwrap();
        for expected in [
            "step=1",
            "ElemId(0)",
            "rz_i=",
            "f32 変換で有限範囲を超えました",
        ] {
            assert!(error.contains(expected), "{error}");
        }
        assert_eq!(recorder.steps.len(), 1);
        assert_eq!(recorder.capacity_curve.len(), 1);
        assert_eq!(recorder.member_history_steps.len(), 1);
        assert_eq!(recorder.confirmed_history.len(), 1);
        assert!(recorder.hinges.is_empty());
        assert!(recorder.shear_yields.is_empty());
        assert!(recorder.wall_history.is_empty());
        assert_eq!(recorder.member_history_steps[0][0].rz_i, 0.0);

        disp.fill(0.0);
        recorder
            .record(0.5, &model, &map, &behaviors, &disp)
            .unwrap();
        let records = recorder.finish();
        assert_eq!(records.capacity_curve[0].step, 0);
        assert_eq!(records.confirmed_history[0].step, 0);
        assert_eq!(records.capacity_curve[1].step, 1);
        assert_eq!(records.confirmed_history[1].step, 1);
        assert_eq!(records.steps[1].load_factor, 0.5);
    }

    #[test]
    fn loaded_wall_owner_and_ordinary_girder_keep_total_resistance_and_same_step_cut_partition() {
        let mut model = super::super::tests::prepared_wall_story_model_with(4000.0, 100_000.0);
        for elem in &mut model.elements {
            elem.rigid_zone = Default::default();
        }
        let map = DofMap::build(&model);
        let heights = super::super::response::story_heights(&model);
        let mut recorder = StepRecorder::new(
            &model,
            &map,
            SeismicDir::X,
            &heights,
            DuctilityMethod::default(),
            crate::nonlinear::pushover::shear_yield::build_shear_yield_thresholds(&model),
            super::super::loads::PhysicalPushoverLoads::empty(),
        );
        for (step, (sign, point)) in [(1.0, false), (-1.0, false), (1.0, true), (-1.0, true)]
            .into_iter()
            .enumerate()
        {
            model.load_cases[0].nodal.clear();
            model.load_cases[0].member = [(ElemId(3), 3000.0), (ElemId(2), 4000.0)]
                .map(|(elem, length)| {
                    MemberLoad::manual(
                        elem,
                        [1.0, 0.0, 0.0],
                        MemberLoadKind::Distributed {
                            a: 0.0,
                            b: length,
                            w1: sign * 2.0,
                            w2: sign * 2.0,
                        },
                    )
                })
                .into();
            if point {
                model.load_cases[0].member[0].kind = MemberLoadKind::Point {
                    a: 2250.0,
                    p: sign * 6000.0,
                };
            }
            let upper_reaction = if point { 4500.0 } else { 3000.0 };
            let wall_shear = 8000.0 + upper_reaction;
            let above_load = if point { 6000.0 } else { 3000.0 };
            let result =
                crate::statics::linear::linear_static_once(&model, model.load_cases[0].id).unwrap();
            let mut displacement = vec![0.0; map.n_active()];
            for node in &model.nodes {
                for d in 0..6 {
                    if let Some(a) = map.active(node.id.index() * 6 + d) {
                        displacement[a as usize] = result.disp[node.id.index()][d];
                    }
                }
            }
            let mut behaviors: Vec<_> = model
                .elements
                .iter()
                .map(|elem| sepika_element::factory::build_behavior(elem, &model))
                .collect();
            let (legacy_rhs, loads) = crate::common::linear_load::prepare_nonlinear_loads(
                &model,
                &map,
                &behaviors,
                &model.load_cases[0],
            )
            .unwrap();
            let horizontal_rhs: f64 = model
                .nodes
                .iter()
                .filter_map(|node| map.active(node.id.index() * 6))
                .map(|a| legacy_rhs[a as usize])
                .sum();
            assert!(horizontal_rhs.abs() < 1e-7);
            crate::common::elem_loop::apply_du_trial_with_member_loads(
                &model,
                &map,
                &mut behaviors,
                &displacement,
                &loads,
            )
            .unwrap();
            for behavior in &mut behaviors {
                behavior.commit_state();
            }
            let responses =
                super::super::geom::member_recording_responses(&model, &behaviors).unwrap();
            assert!(responses[2].is_some());
            let column = responses[3].as_ref().unwrap();
            for end in [0, 1] {
                assert!(
                    (column.physical_frame_end_force_global[end * 6]
                        + sign
                            * if end == 0 {
                                6000.0 - upper_reaction
                            } else {
                                upper_reaction
                            })
                    .abs()
                        < 1e-5
                );
            }
            let applied: f64 = column
                .section
                .applied_nodal_forces_global()
                .iter()
                .map(|end| end[0])
                .sum();
            assert!((applied - sign * 6000.0).abs() < 1e-7);
            recorder.reference_external = vec![0.0; map.n_active()];
            recorder.constant_external = legacy_rhs;
            recorder.physical_loads = super::super::loads::PhysicalPushoverLoads::new(
                &model,
                &[(model.load_cases[0].id, 1.)],
                super::super::loads::PhysicalPushoverLoads::empty().reference,
            )
            .unwrap();
            recorder
                .record(1.0, &model, &map, &behaviors, &displacement)
                .unwrap();
            let expected_capacity = 14000.0;
            assert!(
                (result.story_shears.as_ref().unwrap()[0][0] - sign * expected_capacity).abs()
                    < 1e-5
            );
            let capacity = &recorder.capacity_curve[step];
            assert!((capacity.base_shear - sign * expected_capacity).abs() < 1e-5);
            assert!((capacity.story_shear[0] - sign * expected_capacity).abs() < 1e-5);
            let cut = &recorder.confirmed_history[step].cuts[0];
            assert_eq!(
                cut.forces
                    .iter()
                    .filter(|force| force.elem == ElemId(3))
                    .count(),
                1
            );
            assert!(
                (cut.forces
                    .iter()
                    .find(|force| force.elem == ElemId(3))
                    .unwrap()
                    .force_n
                    - sign * (above_load - upper_reaction))
                    .abs()
                    < 1e-5
            );
            let evaluated = cut.evaluate().unwrap();
            assert!((evaluated.wall_n - sign * (8000.0 + above_load)).abs() < 1e-5);
            assert!(evaluated.frame_n.abs() < 1e-5);
            let wall = recorder
                .wall_history
                .iter()
                .find(|wall| wall.step == step as u32)
                .unwrap()
                .response
                .as_ref()
                .unwrap();
            assert!((wall.qdir_n - sign * wall_shear).abs() < 1e-5);
        }
        assert!(recorder.wall_history[0].response.as_ref().unwrap().qdir_n > 0.0);
    }
    #[test]
    fn rc_beam_hinge_threshold_and_confirmed_end_response() {
        use sepika_core::model::{AnalysisKind, ForceRegime};
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_element::factory::{build_nonlinear_behavior, StrengthBasis};
        for (regime, near_balance) in [
            (ForceRegime::Fiber, false),
            (ForceRegime::ConcentratedSpring, false),
            (ForceRegime::Fiber, true),
        ] {
            let mut model = super::super::tests::prepared_wall_story_model_with(4000.0, 100_000.0);
            model.elements.remove(0);
            for (i, e) in model.elements.iter_mut().enumerate() {
                e.id = ElemId(i as u32);
                e.rigid_zone = Default::default();
            }
            let beam = 1;
            model.elements[beam].force_regime = regime;
            if regime == ForceRegime::ConcentratedSpring {
                model.set_member_rc_beam_reference(ElemId(1), Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce));
            }
            let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[2].shape else {
                unreachable!()
            };
            rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
            rebar.cover = 47.0;
            rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
            rebar.top = vec![if regime == ForceRegime::Fiber { 5 } else { 4 }];
            rebar.bottom = vec![4];
            if near_balance {
                rebar.main_dia = RebarSize::Standard(StandardRebar::D29);
                rebar.top = vec![2];
                rebar.bottom = vec![2];
                rebar.cover = 37.0;
                let shape = SectionShape::RcBeamRect {
                    b: 480.0,
                    d: 202.0,
                    rebar: rebar.clone(),
                };
                let old = &model.sections[2];
                let mut sec = shape.to_section(old.id, "RC480×202".into());
                sec.material = old.material;
                sec.rebar_material = old.rebar_material;
                sec.shear_rebar_material = old.shear_rebar_material;
                sec.frame_use = old.frame_use;
                model.sections[2] = sec;
                model.materials[0].fc = Some(18.0);
                model.materials[1].name = "SD490".into();
                model.materials[1].fy = Some(490.0);
            }
            let map = DofMap::build(&model);
            let heights = super::super::response::story_heights(&model);
            let new_recorder = || {
                StepRecorder::new(
                    &model,
                    &map,
                    SeismicDir::X,
                    &heights,
                    DuctilityMethod::default(),
                    super::super::shear_yield::build_shear_yield_thresholds(&model),
                    super::super::loads::PhysicalPushoverLoads::empty(),
                )
            };
            let mut behaviors: Vec<_> = model
                .elements
                .iter()
                .map(|e| {
                    if e.id == ElemId(beam as u32) {
                        build_nonlinear_behavior(
                            e,
                            &model,
                            StrengthBasis::MaterialStrength,
                            AnalysisKind::Incremental,
                            None,
                        )
                    } else {
                        sepika_element::factory::build_behavior(e, &model)
                    }
                })
                .collect();
            let mut recorder = new_recorder();
            let mut control = new_recorder();
            recorder.beam_faces =
                super::super::rc_beam_faces::BeamFaces::unloaded(&model, &behaviors, false);
            let mut disp = vec![0.0; map.n_active()];
            let mut du = sepika_element::behavior::LocalVec {
                data: smallvec::smallvec![0.0; 12],
            };
            let point = MemberLoad::manual(
                ElemId(1),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point {
                    a: 300.0,
                    p: 1000.0,
                },
            );
            let ctx = sepika_element::behavior::Ctx { model: &model };
            if regime == ForceRegime::Fiber && !near_balance {
                let mut missing = new_recorder();
                missing.beam_faces =
                    super::super::rc_beam_faces::BeamFaces::unloaded(&model, &behaviors, false);
                behaviors[beam]
                    .update_state_with_member_loads(&du, std::slice::from_ref(&point), false, &ctx)
                    .unwrap();
                recorder
                    .trial_cuts(0.0, &model, &map, &behaviors, &disp)
                    .unwrap();
                missing.record(0., &model, &map, &behaviors, &disp).unwrap();
                behaviors[beam].revert_state();
                missing.record(1., &model, &map, &behaviors, &disp).unwrap();
                for step in missing.member_history_steps {
                    assert_eq!(
                        step[beam].rc_beam_faces[0],
                        Err(super::super::RcBeamFaceIssue::Forces)
                    );
                    assert!(step[beam].rc_beam_faces[1].is_ok());
                }
            }
            du.data[8] = if near_balance { 2.0 } else { 0.5 };
            for step in 1..=if near_balance { 15 } else { 36 } {
                behaviors[beam].update_state(&du, true, &ctx).unwrap();
                behaviors[beam].commit_state();
                disp[map.active(14).unwrap() as usize] += du.data[8];
                control
                    .record(step as f64, &model, &map, &behaviors, &disp)
                    .unwrap();
                recorder
                    .record(step as f64, &model, &map, &behaviors, &disp)
                    .unwrap();
            }
            let observable = |r: &StepRecorder<'_>| {
                bincode::serialize(&(
                    &r.capacity_curve,
                    &r.steps,
                    &r.hinges,
                    &r.shear_yields,
                    r.qu(),
                ))
                .unwrap()
            };
            assert_eq!(observable(&recorder), observable(&control));
            let records = recorder.finish();
            use sepika_element::behavior::RcBeamEndState::*;
            let first_step = |end: usize, state| {
                records
                    .member_history_steps
                    .iter()
                    .position(|r| r[beam].rc_beam_ends[end] == state)
            };
            let first_marker = records.hinges.iter().find(|h| {
                h.elem == ElemId(1) && !matches!(h.level, super::super::HingeLevel::Crack)
            });
            if regime == ForceRegime::ConcentratedSpring {
                assert!(records
                    .member_history_steps
                    .iter()
                    .all(|s| s[beam].rc_beam_ends == [Unavailable; 2]
                        && s[beam].rc_beam_faces
                            == [Err(super::super::RcBeamFaceIssue::Unavailable); 2]));
            } else if near_balance {
                assert!(first_marker.is_none());
                for end in 0..2 {
                    assert_eq!(first_step(end, CompressionLimit), Some(12));
                    assert_eq!(first_step(end, TopYield), None);
                    assert_eq!(first_step(end, BottomYield), None);
                }
            } else {
                let marker = first_marker.unwrap();
                assert_eq!((marker.step, marker.pos), (11, 0.0));
                let at_ten = &records.member_history_steps[10][beam];
                let at_eleven = &records.member_history_steps[11][beam];
                // 下端4-D22と上端5-D22の略算値を独立に比較する。
                assert!(-at_ten.mz_i < 279.765e6 && -at_eleven.mz_i >= 279.765e6);
                assert!((-349.706e6..-279.765e6).contains(&at_ten.mz_j));
                assert_eq!(at_eleven.rc_beam_ends, [BeforeYield; 2]);
                assert_eq!(
                    records.member_history_steps[10][beam].rc_beam_ends,
                    [BeforeYield; 2]
                );
                assert_eq!(first_step(0, BottomYield), None);
                assert_eq!(first_step(1, TopYield), None);
                assert_eq!(first_step(1, CompressionLimit), Some(35));
                for r in &records.member_history_steps {
                    let [i, j] = r[beam].rc_beam_faces.map(Result::unwrap);
                    assert_eq!([i.state, j.state], [BeforeYield; 2]);
                    assert!(i.mz > 0.0 && j.mz < 0.0);
                }
                let [i, j] = records.member_history_steps[25][beam]
                    .rc_beam_faces
                    .map(Result::unwrap);
                approx::assert_abs_diff_eq!(i.mz, 461.471e6, epsilon = 500.);
                approx::assert_abs_diff_eq!(j.mz, -515.351e6, epsilon = 500.);
                approx::assert_abs_diff_eq!(i.n, -1173.511e3, epsilon = 0.5);
            }
        }
    }

    #[test]
    fn elastic_wall_girders_skip_yield_events_while_ordinary_girders_keep_them() {
        for with_wall in [true, false] {
            let mut model = super::super::tests::prepared_wall_story_model_with(4000.0, 100_000.0);
            if !with_wall {
                model
                    .elements
                    .retain(|elem| elem.kind != sepika_core::model::ElementKind::Wall);
            }
            let index = model
                .elements
                .iter()
                .position(|elem| elem.id == ElemId(2))
                .unwrap();
            let mut behaviors: Vec<_> = model
                .elements
                .iter()
                .map(|elem| sepika_element::factory::build_behavior(elem, &model))
                .collect();
            let mut du = sepika_element::behavior::LocalVec {
                data: smallvec::smallvec![0.0;12],
            };
            du.data[8] = 10000.0;
            behaviors[index]
                .update_state(&du, true, &sepika_element::behavior::Ctx { model: &model })
                .unwrap();
            let responses =
                super::super::geom::member_recording_responses(&model, &behaviors).unwrap();
            let thresholds = super::super::hinge::compute_hinge_thresholds(&model);
            let shear = super::super::shear_yield::build_shear_yield_thresholds(&model);
            assert_eq!(
                thresholds[index].iter().all(|th| th.mc_nmm == 0.0),
                with_wall
            );
            assert_eq!(shear[index].y.qy(0.0).is_infinite(), with_wall);
            let mut hinges = vec![];
            let mut shear_events = vec![];
            super::super::hinge::track_hinges(
                &model,
                &behaviors,
                &responses,
                &thresholds,
                &vec![
                    super::super::ductility::EndState {
                        mu: [20.0; 2],
                        steel: None
                    };
                    behaviors.len()
                ],
                0,
                &mut hinges,
            );
            super::super::shear_yield::track_shear_yield(
                &model,
                &behaviors,
                &responses,
                &shear,
                0,
                &mut shear_events,
            )
            .unwrap();
            assert_eq!(
                hinges.iter().any(|event| event.elem == ElemId(2)),
                !with_wall
            );
            assert_eq!(
                shear_events.iter().any(|event| event.elem == ElemId(2)),
                !with_wall
            );
        }
    }
}
