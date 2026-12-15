use super::super::*;

use crate::app::result_validity::decode_recorded_input;
use sepika_job::member_design::{
    check_members, DesignLoad, MemberDesignInput, MemberDesignLoad, SavedSteelBeamInput,
};
use sepika_solver::statics::linear::StaticOnce;

fn unique_static_result<'a>(
    mut responses: impl Iterator<Item = &'a StaticOnce>,
) -> Result<&'a StaticOnce, &'static str> {
    let response = responses
        .next()
        .ok_or("選択した荷重状態の保存解析結果がありません")?;
    if responses.next().is_some() {
        return Err("選択した荷重状態の保存解析結果が重複しています");
    }
    Ok(response)
}

impl StaticCaseKey {
    fn design_load(self) -> DesignLoad<'static> {
        match self {
            Self::User(id) => DesignLoad::Case(id),
            Self::Seismic(dir) => DesignLoad::Seismic(dir),
        }
    }
}

impl ModelScoped {
    fn selected_design_load(&self) -> Result<DesignLoad<'_>, String> {
        match self.last_static {
            Some(StaticKey::Case(key)) => Ok(key.design_load()),
            Some(StaticKey::Combo(index)) => self
                .results
                .as_ref()
                .and_then(|r| r.combos.get(index))
                .map(|(name, _)| DesignLoad::Combination(name))
                .ok_or_else(|| "選択組合せの解析結果がありません".into()),
            None => Err("検定対象が選択されていません".into()),
        }
    }
}

impl App {
    pub(in crate::app) fn saved_steel_beam_input(&self) -> Result<SavedSteelBeamInput, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("鋼梁の保存解析結果がありません")?;
        let key = self
            .selected_design_source()
            .ok_or("鋼梁の解析結果の選択がありません")?;
        let (load, response) = match &key {
            ResultInputKey::Static(key) => (
                key.design_load(),
                unique_static_result(
                    bundle
                        .statics
                        .iter()
                        .filter(|(stored, _)| stored == key)
                        .map(|(_, r)| r),
                )?,
            ),
            ResultInputKey::Combo(name) => (
                DesignLoad::Combination(name),
                unique_static_result(
                    bundle
                        .combos
                        .iter()
                        .filter(|(stored, _)| stored == name)
                        .map(|(_, r)| r),
                )?,
            ),
            _ => unreachable!("静的荷重ケースまたは組合せのみ"),
        };
        let mut records = bundle
            .input_records
            .iter()
            .filter(|(stored, _)| *stored == key);
        let (_, bytes) = records
            .next()
            .ok_or("選択した解析結果の生成入力がありません")?;
        if records.next().is_some() {
            return Err("選択した解析結果の生成入力が重複しています".into());
        }
        self.require_result_input(key.clone())?;
        let recorded = decode_recorded_input(&key, bytes, None)?.model;
        load.saved_steel_beam_input(&self.core.model, &recorded, response, &bundle.member_forces)
    }

    /// 選択対象の保存係数・種別による状態。単独ケースと組合せを区別する。
    pub fn selected_design_load_state(
        &self,
    ) -> Result<sepika_core::load_combo::DesignLoadState, String> {
        self.core
            .scoped
            .selected_design_load()?
            .state(&self.core.model)
    }

    /// 選択した静的解析結果と床の検定結果を更新する。失敗した場合は以前の検定結果を残さない。
    pub fn run_design_check(&mut self) {
        self.run_design_check_with_gravity(|model, lc| {
            sepika_job::compute::compute_linear_static(model.clone(), lc).ok()
        });
    }

    pub(in crate::app) fn run_design_check_with_gravity(
        &mut self,
        solve_gravity: impl FnMut(
            &sepika_core::model::Model,
            sepika_core::ids::LoadCaseId,
        ) -> Option<sepika_solver::statics::linear::StaticOnce>,
    ) {
        self.retain_study_view_references();
        if self.core.scoped.staleness.results_stale && self.reject_unsupported_panel_results(false)
        {
            return;
        }
        let frame_design_requested = self.core.scoped.last_static.is_some()
            || self.core.scoped.results.as_ref().is_some_and(|r| {
                !r.member_forces.is_empty()
                    || !r.panel_moments.is_empty()
                    || !r.joint_checks.is_empty()
            });
        self.core.scoped.staleness.design_stale = true;
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.clear_design_results();
        }
        if frame_design_requested {
            if let Err(reason) = self.core.model.validate_local_frames() {
                self.report_error(reason);
                return;
            }
            if let Err(reason) = sepika_design_jp::validate_model_steel_inputs(&self.core.model) {
                self.report_error(reason);
                return;
            }
        }
        if let Err(reason) = self.apply_rigid_zones_for_analysis() {
            self.report_error(reason);
            return;
        }
        let has_frame_forces = self
            .core
            .scoped
            .results
            .as_ref()
            .is_some_and(|r| !r.member_forces.is_empty() || !r.panel_moments.is_empty());
        if has_frame_forces || self.core.scoped.last_static.is_some() {
            if let Err(reason) = self.require_selected_static_input() {
                self.report_error(reason);
                return;
            }
        }
        let floor_supports = match sepika_design_jp::floor::check_floor_supports(&self.core.model) {
            Ok(supports) => supports,
            Err(error) => {
                self.report_error(error);
                return;
            }
        };
        self.core
            .scoped
            .results
            .get_or_insert_with(ResultsBundle::default);
        let load = MemberDesignLoad::resolve(
            &self.core.model,
            self.core.scoped.selected_design_load(),
            self.core.design_term,
        );
        self.core.design_term = load.term;
        let results = self.core.scoped.results.as_ref().unwrap();
        let wall_case = match self.core.scoped.last_static {
            Some(StaticKey::Case(StaticCaseKey::User(id))) => format!("case:{}", id.0),
            Some(StaticKey::Case(key)) => format!("case:{key:?}"),
            Some(StaticKey::Combo(idx)) => results
                .combos
                .get(idx)
                .map(|(name, _)| format!("combo:{idx}:{name}"))
                .unwrap_or_else(|| format!("combo:{idx}")),
            None => "未選択".into(),
        };
        let selected_response = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => results
                .statics
                .iter()
                .find(|(stored_key, _)| *stored_key == key)
                .map(|(_, response)| response),
            Some(StaticKey::Combo(index)) => {
                results.combos.get(index).map(|(_, response)| response)
            }
            None => None,
        };
        let report = if frame_design_requested {
            let input = MemberDesignInput {
                load,
                wall_case: &wall_case,
                selected_response,
                member_forces: &results.member_forces,
                panel_moments: &results.panel_moments,
                steel_beam_input: self.saved_steel_beam_input(),
            };
            match check_members(
                &self.core.model,
                &self.core.analysis_cfg,
                input,
                solve_gravity,
            ) {
                Ok(report) => report,
                Err(reason) => {
                    self.report_error(reason);
                    return;
                }
            }
        } else {
            sepika_design_jp::MemberDesignCheckReport::default()
        };
        let joint_checks = report
            .joint_checks
            .into_iter()
            .map(|(node, label, outcome)| JointCheck {
                node,
                label,
                outcome,
            })
            .collect();
        let (beam_checks, slab_checks, support_errors) = match floor_supports.design() {
            Ok(checks) => checks,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        };

        let member_checks = group_member_checks(report.member_checks);

        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.member_checks = member_checks;
            bundle.rc_column_ductility_advisories = report.rc_column_ductility_advisories;
            bundle.joint_checks = joint_checks;
            bundle.wall_checks = report.wall_checks;
            bundle.beam_checks = beam_checks;
            bundle.slab_checks = slab_checks;
            bundle.design_contract_version =
                Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION);
            self.core.scoped.staleness.design_stale = false;
            self.clear_result_contract_notice();
        }
        self.record_design_input();
        if !support_errors.is_empty() {
            self.report_error(format!("床板・小梁検定: {}", support_errors.join(" / ")));
        }
    }
}
