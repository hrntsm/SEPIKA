use super::{Direction, DirectionInput, RcBeamConfirmation};
use crate::app::references::RecordedSettings;
use crate::app::result_validity::{decode_recorded_input, ResultInputKey};
use crate::app::App;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;
use sepika_design_jp::joint_wiring::{rc_beam_face_capacity, rc_beam_face_yield};
use sepika_design_jp::ultimate::{
    RcUltimateBeamHingeShear, RcUltimateBeamHingeShearDirectionDemand, StaticBeamHingeMechanism,
};
use sepika_solver::nonlinear::pushover::{
    MemberHistory, MemberShearDiagnostic, PushoverMemberResponse, PushoverResult, PushoverSign,
};
use sepika_solver::statics::analysis::SeismicDir;

#[cfg(any(test, feature = "test-support"))]
pub mod fixture;
#[cfg(test)]
mod tests;

pub fn face_positions(model: &Model, id: ElemId) -> Result<[f64; 2], String> {
    let elem = model.element(id).ok_or("対象の大梁がありません")?;
    element_face_positions(model, elem)
}

fn element_face_positions(
    model: &Model,
    elem: &sepika_core::model::ElementData,
) -> Result<[f64; 2], String> {
    let [i, j] = girder_column_faces(model, elem, &NodeAdjacency::primary_frame(model))
        .ok_or("大梁の実柱面を特定できません")?;
    Ok([i?.position_mm, j?.position_mm])
}

pub struct BeamFaces {
    pub positions_mm: [f64; 2],
    pub clear_span_mm: f64,
    /// 降伏照合用の略算耐力 [N·mm]。i端・j端ごとに局所上・下の順。
    pub capacities_nmm: [Option<[f64; 2]>; 2],
}

pub fn beam_faces(model: &Model, id: ElemId) -> Result<BeamFaces, String> {
    let elem = model.element(id).ok_or("対象の大梁がありません")?;
    let positions_mm = element_face_positions(model, elem)?;
    let capacities_nmm = [0, 1].map(|end| {
        let assigned = model.member_at_position(elem, sepika_core::model::MemberPosition::end(end));
        match [true, false].map(|side| rc_beam_face_capacity(model, &assigned, side)) {
            [Ok(top), Ok(bottom)] => Some([top, bottom]),
            _ => None,
        }
    });
    Ok(BeamFaces {
        positions_mm,
        clear_span_mm: positions_mm[1] - positions_mm[0],
        capacities_nmm,
    })
}

/// 指定した確定ステップまでの RC 梁の最初のせん断照査診断を i 端、j 端、可撓部区間の順に返す。
pub fn beam_shear_diagnostics(
    run: &PushoverResult,
    id: ElemId,
    step: u32,
) -> impl Iterator<Item = &MemberShearDiagnostic> {
    [Some(true), Some(false), None]
        .into_iter()
        .filter_map(move |location| {
            run.shear_diagnostics
                .iter()
                .filter(|issue| {
                    issue.is_rc && issue.elem == id && issue.step <= step && issue.at_i == location
                })
                .min_by_key(|issue| issue.step)
        })
}

fn values(inputs: &[String; 2], scale: f64, label: &str) -> Result<[f64; 2], String> {
    let number = |index: usize| {
        inputs[index]
            .trim()
            .parse::<f64>()
            .ok()
            .map(|v| v * scale)
            .filter(|v| v.is_finite())
            .ok_or_else(|| {
                format!(
                    "{}端の{label}に有限の数値を指定してください",
                    ["i", "j"][index]
                )
            })
    };
    Ok([number(0)?, number(1)?])
}

pub struct Evidence<'a> {
    run: &'a PushoverResult,
    step: u32,
    member: &'a PushoverMemberResponse,
    history: &'a MemberHistory,
    positions_mm: [f64; 2],
    pub moments_nmm: [f64; 2],
}

impl App {
    pub fn beam_run(
        &self,
        axis: SeismicDir,
        sign: PushoverSign,
    ) -> Result<&PushoverResult, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .filter(|b| b.analysis_contract_version == Some(ANALYSIS_CONTRACT_VERSION))
            .ok_or("現在の解析契約に対応する結果がありません")?;
        let current = bundle
            .pushover_for_dir(axis)
            .ok_or("この軸の増分解析結果がありません")?;
        let opposite = bundle.rc_beam_opposite_runs[usize::from(axis == SeismicDir::Y)].as_deref();
        let mut runs = [Some(current), opposite]
            .into_iter()
            .flatten()
            .filter(|run| run.wall_run.as_ref().is_some_and(|r| r.sign == sign));
        let run = runs.next().ok_or("この方向の増分解析結果がありません")?;
        if runs.next().is_some() {
            return Err("同じ軸・符号の解析が重複しています".into());
        }
        Ok(run)
    }

    pub fn beam_evidence(
        &self,
        id: ElemId,
        axis: SeismicDir,
        sign: PushoverSign,
        selected_step: u32,
    ) -> Result<Evidence<'_>, String> {
        let run = self.beam_run(axis, sign)?;
        let record = run.reference_response(axis, selected_step)?;
        if let Some(reason) = &run.steel_design_issue {
            return Err(reason.clone());
        }
        if let Some(reason) = sepika_job::holding::points::rc_wall_shear_limit_reason(run) {
            return Err(reason);
        }
        use sepika_design_jp::steel::limits::SteelLimitCriteria;
        if let Some(limit) = run
            .steel_limit_checks
            .iter()
            .find(|event| event.step <= selected_step && event.check.prevents_design_adoption())
        {
            return Err(format!(
                "鋼部材 ID {}：{}",
                limit.check.member.0, limit.check.detail
            ));
        }
        let identity = run.wall_run.as_ref().ok_or("解析runを特定できません")?;
        let generation = identity
            .input_generation
            .as_ref()
            .ok_or("入力世代がありません")?;
        let key = ResultInputKey::Pushover(axis);
        let RecordedSettings::Analysis { cfg, .. } =
            decode_recorded_input(&key, generation, None)?.settings
        else {
            return Err("解析条件がありません".into());
        };
        if cfg.push_sign != sign
            || cfg.push_dir != axis
            || *generation != self.result_input_with_settings(&key, *cfg)
        {
            return Err("解析の入力・方向・符号を現在のモデルと照合できません".into());
        }
        let model = &self.core.model;
        let terms = sepika_design_jp::design_load::ultimate_gravity_terms(model)?;
        if !identity.gravity_applied || identity.gravity_terms != terms || terms.is_empty() {
            return Err("初期重力と選択中の長期架構用組合せが一致しません".into());
        }
        let step = selected_step as usize;
        if run
            .steps
            .first()
            .is_none_or(|initial| initial.load_factor != 0.0)
            || run.steps[..=step].iter().any(|s| {
                !s.load_factor.is_finite() || !s.base_shear.is_finite() || !s.top_disp.is_finite()
            })
        {
            return Err("初期重力からの確定応答を確認できません".into());
        }
        let factor = run.steps[step].load_factor;
        if factor <= 0.0 {
            return Err("水平加力後の確定ステップが必要です".into());
        }
        let member = record
            .members
            .iter()
            .find(|m| m.elem == id && m.wall_shear_signed.is_none())
            .ok_or("採用したステップに対象梁の確定応答がありません")?;
        if run
            .shear_yields
            .iter()
            .any(|event| event.elem == id && event.step <= selected_step)
        {
            return Err("採用したステップまでに梁がせん断降伏しています".into());
        }
        let mut histories = run.member_history.iter().filter(|h| h.elem == id);
        let history = histories.next().ok_or("対象梁の実柱面の履歴がありません")?;
        if histories.next().is_some() || history.records.len() != run.steps.len() {
            return Err("対象梁の履歴が重複または不足しています".into());
        }
        let positions_mm = face_positions(model, id)?;
        let [i, j] = history.records[step].rc_beam_faces;
        let faces = [
            i.map_err(|e| format!("i端：{e}"))?,
            j.map_err(|e| format!("j端：{e}"))?,
        ];
        if faces.map(|f| f.position_mm) != positions_mm
            || faces
                .iter()
                .any(|f| f.step != selected_step || !f.mz.is_finite())
        {
            return Err("両実柱面で同じ確定ステップの強軸曲げを確認できません".into());
        }
        Ok(Evidence {
            run,
            step: selected_step,
            member,
            history,
            positions_mm,
            moments_nmm: faces.map(|f| f.mz),
        })
    }
}

impl Evidence<'_> {
    pub fn evaluate(
        &self,
        model: &Model,
        beam: &RcBeamConfirmation,
        direction: &DirectionInput,
    ) -> Result<(RcUltimateBeamHingeShear, String), String> {
        let i_top = direction
            .i_top
            .ok_or("両端の局所引張側を指定してください")?;
        let id = self.history.elem;
        let elem = model.element(id).ok_or("対象の大梁がありません")?;
        if self.step != direction.step {
            return Err("確認入力と評価点のステップが一致しません".into());
        }
        let bounds = values(&direction.bounds_kn_m, 1e6, "曲げ耐力上限")?;
        for (end, top) in [i_top, !i_top].into_iter().enumerate() {
            let label = ["i端", "j端"][end];
            let assigned =
                model.member_at_position(elem, sepika_core::model::MemberPosition::end(end));
            let capacity = rc_beam_face_capacity(model, &assigned, top)?;
            if !rc_beam_face_yield(
                self.history,
                end,
                self.positions_mm[end],
                top,
                self.step,
                capacity,
            )
            .map_err(|reason| format!("{label}：{reason}"))?
            {
                return Err(format!("{label}の実柱面で対象側の強軸曲げ耐力到達と全主筋の引張降伏先行を確認できません"));
            }
            if bounds[end] < self.moments_nmm[end].abs() {
                return Err(format!(
                    "{label}の曲げ耐力上限が実柱面の作用曲げを下回っています"
                ));
            }
        }
        if !direction.mechanism
            || !direction.bars_and_anchorage
            || direction.reference.trim().is_empty()
        {
            return Err("両端降伏の先行・釣合い、実配筋・定着と根拠資料を確認してください".into());
        }
        let demand = RcUltimateBeamHingeShearDirectionDemand {
            mechanism: if i_top {
                StaticBeamHingeMechanism::ITopJBottom
            } else {
                StaticBeamHingeMechanism::IBottomJTop
            },
            yield_moment_bounds_nmm: bounds,
            support_transfer_confirmed: direction.support_transfer,
        };
        let q0_n = values(&beam.q0_kn, 1e3, "常時せん断力 Q0")?;
        let result = demand.check(model, id, self.positions_mm, q0_n, beam.envelope)?;
        let run = self.run;
        let bytes = rmp_serde::to_vec_named(&(
            &run.wall_run,
            &run.shear_diagnostics,
            self.member,
            &run.steps[self.step as usize],
            self.history,
            self.positions_mm,
            &beam.q0_kn,
            beam.envelope,
            direction,
        ))
        .map_err(|e| format!("確認根拠を照合できません（{e}）"))?;
        Ok((result, crate::summary::input_generation_hash(&bytes)))
    }
}

impl Direction {
    fn checked(
        &self,
        candidate: Result<(RcUltimateBeamHingeShear, String), String>,
    ) -> Result<RcUltimateBeamHingeShear, String> {
        let (result, digest) = candidate?;
        match &self.confirmed {
            Some(previous) if *previous == digest => Ok(result),
            Some(_) => {
                Err("確認時の解析・評価点または入力と一致しません。再確認してください".into())
            }
            None => Err("この方向の確認が必要です".into()),
        }
    }
}

impl App {
    pub fn rc_beam_hinge_targets(&self) -> Vec<(ElemId, String)> {
        use sepika_core::section_shape::SectionShape;
        use sepika_design_jp::MemberKind;
        let model = &self.core.model;
        self.core
            .model
            .elements
            .iter()
            .filter_map(|elem| {
                let section = model.element_section(elem)?;
                (matches!(section.shape, Some(SectionShape::RcBeamRect { .. }))
                    && MemberKind::try_of_element(elem, model).ok()? == MemberKind::Girder)
                    .then(|| (elem.id, format!("部材 {} · {}", elem.id.0, section.name)))
            })
            .collect()
    }

    pub fn rc_beam_confirmation(&self, id: ElemId) -> Option<&RcBeamConfirmation> {
        self.core
            .scoped
            .results
            .as_ref()?
            .rc_beam_confirmations
            .get(&id)
    }

    /// 方向別の入力と確認状態を保存する。照合時には採用した増分解析と入力の一致を再確認する。
    pub fn save_rc_beam_confirmation(
        &mut self,
        id: ElemId,
        beam: RcBeamConfirmation,
    ) -> Result<(), &'static str> {
        let bundle = self
            .core
            .scoped
            .results
            .as_mut()
            .ok_or("解析結果がありません")?;
        if bundle.rc_beam_confirmations.get(&id) != Some(&beam) {
            bundle.rc_beam_confirmations.insert(id, beam);
            self.core.scoped.staleness.unsaved_changes = true;
        }
        Ok(())
    }
}

impl RcBeamConfirmation {
    /// i・j 端の常時せん断力 \[kN\] と包絡の確認状態。
    pub fn common_input(&self) -> (&[String; 2], bool) {
        (&self.q0_kn, self.envelope)
    }

    /// 常時せん断力 \[kN\] または包絡の変更時は、全方向を再確認の対象にする。
    pub fn set_common_input(&mut self, q0_kn: [String; 2], envelope: bool) {
        if self.q0_kn != q0_kn || self.envelope != envelope {
            self.q0_kn = q0_kn;
            self.envelope = envelope;
            for direction in self.by_axis.iter_mut().flatten() {
                direction.confirmed = None;
            }
        }
    }

    pub fn direction(&self, axis: SeismicDir, sign: PushoverSign) -> &DirectionInput {
        &self.by_axis[usize::from(axis == SeismicDir::Y)]
            [usize::from(sign == PushoverSign::Negative)]
        .input
    }

    /// 確定ステップの入力を更新し、確認済みで解析・配筋と一致する場合のみ照査値を返す。
    pub fn check_direction(
        &mut self,
        app: &App,
        id: ElemId,
        axis: SeismicDir,
        sign: PushoverSign,
        input: DirectionInput,
        confirm: bool,
    ) -> Result<RcUltimateBeamHingeShear, String> {
        let candidate = app
            .beam_evidence(id, axis, sign, input.step)
            .and_then(|ev| ev.evaluate(&app.core.model, self, &input));
        self.apply_direction(axis, sign, input, candidate, confirm)
    }

    pub fn apply_direction(
        &mut self,
        axis: SeismicDir,
        sign: PushoverSign,
        input: DirectionInput,
        candidate: Result<(RcUltimateBeamHingeShear, String), String>,
        confirm: bool,
    ) -> Result<RcUltimateBeamHingeShear, String> {
        let direction = &mut self.by_axis[usize::from(axis == SeismicDir::Y)]
            [usize::from(sign == PushoverSign::Negative)];
        if direction.input != input {
            direction.confirmed = None;
            direction.input = input;
        }
        if confirm {
            direction.confirmed = candidate.as_ref().ok().map(|(_, digest)| digest.clone());
        }
        direction.checked(candidate)
    }
}
