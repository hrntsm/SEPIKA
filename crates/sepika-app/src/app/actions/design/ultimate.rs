use super::super::*;
use sepika_design_jp::ultimate::rc_ultimate_kind;
use sepika_job::ultimate_demand::{DemandError, UltimateIssue};
use sepika_solver::nonlinear::pushover::{story_response::EvaluationPurpose, PushoverResult};

impl App {
    /// RC部材の終局検定。必須需要の不足はエラー、内法長さや照査の適用条件の不足は部材別の未検定理由を返す。
    pub fn compute_ultimate_checks(
        &mut self,
    ) -> Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, String> {
        let result = self
            .apply_rigid_zones_for_analysis()
            .map_err(UltimateIssue::from)
            .and_then(|()| self.ultimate_review());
        self.record_ultimate(&result, false);
        result.map_err(|issue| issue.message)
    }

    pub fn run_ultimate_review(
        &mut self,
    ) -> Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, UltimateIssue> {
        let result = self.ultimate_review();
        self.record_ultimate(&result, false);
        result
    }

    /// 選択方向・符号の保有耐力比較用に採用した確定総応答で終局検定を記録する。
    /// 現在の解析条件と一致しない場合は直近の解析や静的応力に切り替えずに失敗する。
    pub fn run_adopted_ultimate_review(
        &mut self,
    ) -> Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, UltimateIssue> {
        if !self.core.ultimate_use_pushover {
            return Err("終局検定の応力源に確定総応答を指定してください"
                .to_owned()
                .into());
        }
        let result = self
            .ultimate_demand_from_pushover(true)
            .and_then(|demand| self.check_ultimate_demand(demand));
        self.record_ultimate(&result, true);
        result
    }

    pub(in crate::app) fn adopted_qu(
        &self,
        dir: SeismicDir,
        sign: sepika_solver::nonlinear::pushover::PushoverSign,
    ) -> Option<&PushoverResult> {
        let bundle = self.core.scoped.results.as_ref()?;
        let input = bundle.holding_evaluations.iter().find(|e| {
            e.point.direction == dir
                && e.conditions.push_sign == sign
                && e.point.purpose == EvaluationPurpose::HoldingCapacity
        })?;
        (self.holding_evaluation_is_current(input)
            && input.run.capacity_evaluation.as_ref().is_some_and(|p| {
                p.run_id == input.point.run_id
                    && p.step == input.point.step
                    && p.direction == dir
                    && p.purpose == input.point.purpose
                    && p.input_generation == input.point.input_generation
            }))
        .then_some(&input.run)
    }

    fn record_ultimate(
        &mut self,
        result: &Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, UltimateIssue>,
        adopted_qu: bool,
    ) {
        use crate::app::diagnostics::{DiagnosticSection, Status};
        let scope = DiagnosticScope::Ultimate(
            self.core.scoped.pushover_view_dir,
            self.core.analysis_cfg.push_sign,
            self.core.ultimate_use_pushover,
        );
        let mut row = DiagnosticSection::new(scope, Status::Current);
        match result {
            Ok(checks) => {
                for check in checks {
                    for d in check.diagnostics() {
                        row.add(d);
                    }
                }
            }
            Err(issue) => {
                row.status = Status::Failed;
                row.add(Diagnostic::new(
                    "D08011",
                    DiagSeverity::Error,
                    &issue.message,
                ));
            }
        }
        self.record_review_from(row, adopted_qu);
    }

    /// 準備済みモデルに対し、入力と採用済みの応答を変更せずに照査する。
    pub fn ultimate_review(
        &self,
    ) -> Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, UltimateIssue> {
        self.check_ultimate_demand(self.ultimate_demand()?)
    }

    fn check_ultimate_demand(
        &self,
        mut demand: Vec<(ElemId, sepika_design_jp::ultimate::MemberDemand)>,
    ) -> Result<Vec<sepika_design_jp::ultimate::UltimateCheck>, UltimateIssue> {
        let mut cutoffs = std::collections::HashMap::new();
        if !self.core.scoped.rc_bond_records.is_empty() {
            let bonds = self.rc_bond_adoptions(
                self.core.scoped.pushover_view_dir,
                self.core.analysis_cfg.push_sign,
            );
            for (id, member) in &mut demand {
                bonds.apply_beam_demand(*id, member, &mut cutoffs);
            }
        }

        let opts = sepika_design_jp::ultimate::UltimateShearOptions {
            upper_strength_factor: self.core.ultimate_upper_factor.max(0.0),
            include_bond: self.core.ultimate_include_bond,
            biaxial_shear: self.core.ultimate_biaxial_shear,
            biaxial_bending: self.core.ultimate_biaxial_bending,
        };
        let checks = sepika_design_jp::ultimate::collect_rc_ultimate_checks_with_cutoffs(
            &self.core.model,
            &demand,
            &opts,
            &cutoffs,
        )?;

        let has_rc_rect = self.core.model.elements.iter().any(|e| {
            e.section
                .and_then(|sid| self.core.model.sections.get(sid.index()))
                .and_then(|s| s.shape.as_ref())
                .and_then(rc_ultimate_kind)
                .is_some()
        });
        if checks.is_empty() {
            if has_rc_rect {
                return Err(
                    "RC 部材の終局検定を算定できませんでした（コンクリート強度 Fc の設定・\
                     有効せいを確認してください）。"
                        .to_string()
                        .into(),
                );
            }
            return Err(
                "終局検定の対象となる RC 部材がありません。RC 断面を割り当ててください。"
                    .to_string()
                    .into(),
            );
        }
        Ok(checks)
    }

    /// 保存長期組合せまたは指定方向の確定総応答から需要を採用する。不足時は拒否する。
    pub fn ultimate_demand_by_elem(
        &self,
    ) -> Result<Vec<(ElemId, sepika_design_jp::ultimate::MemberDemand)>, String> {
        self.ultimate_demand().map_err(|issue| issue.message)
    }

    fn ultimate_demand(
        &self,
    ) -> Result<Vec<(ElemId, sepika_design_jp::ultimate::MemberDemand)>, UltimateIssue> {
        if self.core.ultimate_use_pushover {
            return self.ultimate_demand_from_pushover(false);
        }
        sepika_job::complete_ultimate_static_demand(&self.core.model, |lc| {
            self.require_result_input(ResultInputKey::Static(StaticCaseKey::User(lc)))
                .map_err(|reason| format!("ultimate_static_input_stale: {reason}"))?;
            self.core
                .scoped
                .results
                .as_ref()
                .and_then(|r| {
                    r.statics
                        .iter()
                        .find(|(id, _)| *id == StaticCaseKey::User(lc))
                })
                .map(|(_, result)| result.member_forces.clone())
                .ok_or_else(|| format!("静的ケース {} が未解析です", lc.0))
        })
    }

    fn ultimate_demand_from_pushover(
        &self,
        adopted: bool,
    ) -> Result<Vec<(ElemId, sepika_design_jp::ultimate::MemberDemand)>, UltimateIssue> {
        let dir = self.core.scoped.pushover_view_dir;
        let po = if adopted {
            self.adopted_qu(dir, self.core.analysis_cfg.push_sign)
        } else {
            self.pushover_for(dir)
        };
        self.ultimate_demand_from_confirmed_run(po, adopted).map_err(|reason| {
            let run = po.and_then(|po| po.wall_run.as_ref());
            let point = po.and_then(|po| po.capacity_evaluation.as_ref());
            let generation = |bytes: Option<&Vec<u8>>| {
                bytes.map_or_else(|| "unresolved".into(), |value| crate::summary::input_generation_hash(value))
            };
            let terms = run.map_or_else(
                || "unresolved".into(),
                |run| {
                    run.gravity_terms
                        .iter()
                        .map(|(case, factor)| format!("case={} coefficient={factor}", case.0))
                        .collect::<Vec<_>>()
                        .join(", ")
                },
            );
            let context = format!(
                "mode=confirmed_total purpose=frame_long evaluation_purpose=HoldingCapacity direction={dir:?} run={} input_generation={} selected_run={} selected_generation={} selected_direction={} step={} gravity_terms=[{terms}]",
                run.map_or("unresolved", |run| run.run_id.as_str()),
                generation(run.and_then(|run| run.input_generation.as_ref())),
                point.map_or("unresolved", |point| point.run_id.as_str()),
                generation(point.map(|point| &point.input_generation)),
                point.map_or_else(
                    || "unresolved".into(),
                    |point| format!("{:?}", point.direction)
                ),
                point.map_or_else(|| "unresolved".into(), |point| point.step.to_string()),
            );
            reason.into_issue(&context)
        })
    }

    fn ultimate_demand_from_confirmed_run(
        &self,
        po: Option<&PushoverResult>,
        adopted: bool,
    ) -> Result<Vec<(ElemId, sepika_design_jp::ultimate::MemberDemand)>, DemandError> {
        let dir = self.core.scoped.pushover_view_dir;
        if !adopted {
            self.require_result_input(ResultInputKey::Pushover(dir))
                .map_err(|reason| format!("ultimate_input_stale: {reason}"))?;
        }
        let po = po.ok_or("ultimate_run_missing: 選択方向の増分解析結果がありません")?;
        let run = po
            .wall_run
            .as_ref()
            .ok_or("ultimate_run_missing: run識別がありません")?;
        if !run.gravity_applied || run.gravity_terms.is_empty() {
            return Err(
                "ultimate_gravity_missing: 初期重力なしrunは一般建物の終局判定へ採用できません"
                    .into(),
            );
        }
        if run.gravity_terms
            != sepika_design_jp::design_load::ultimate_gravity_terms(&self.core.model)
                .map_err(DemandError::configuration)?
        {
            return Err(
                "ultimate_gravity_stale: runの初期重力termsと現在入力が一致しません".into(),
            );
        }
        if self.core.ultimate_upper_factor != 1.0 {
            return Err(DemandError::configuration(
                "ultimate_total_unsupported: 確定総応答の上限強度倍率は1のみ対応しています",
            ));
        }
        let point = po.capacity_evaluation.as_ref().ok_or_else(|| {
            DemandError::configuration(
                "ultimate_step_missing: 確定応答の採用stepを明示してください",
            )
        })?;
        if point.direction != dir {
            return Err(DemandError::configuration(
                "ultimate_direction_mismatch: 採用方向が不一致です",
            ));
        }
        sepika_design_jp::secondary::holding_capacity::validate_target_qu_step(
            po,
            &self.core.model,
            point.step,
        )?;
        let response = sepika_design_jp::secondary::holding_capacity::confirmed_response(
            po,
            point,
            EvaluationPurpose::HoldingCapacity,
        )?;
        if point.input_generation
            != self
                .result_input_with_settings(&ResultInputKey::Pushover(dir), self.core.analysis_cfg)
        {
            return Err("ultimate_generation_stale: 確定応答の生成入力が現在の計算入力と一致しません。増分解析を再実行し、採用stepを明示してください".into());
        }
        let line_response: Vec<_> = response
            .members
            .iter()
            .filter(|r| r.wall_shear_signed.is_none())
            .cloned()
            .collect();
        if let Some(member) = self.core.model.elements.iter().find(|member| {
            self.core
                .model
                .element_section(member)
                .and_then(|s| s.shape.as_ref())
                .and_then(rc_ultimate_kind)
                .is_some()
                && !line_response
                    .iter()
                    .any(|response| response.elem == member.id)
        }) {
            return Err(DemandError::member(
                member.id,
                "ultimate_response_missing: 必要部材の確定総応答がありません",
            ));
        }
        sepika_design_jp::ultimate::member_demand_from_pushover(&line_response, None)
            .ok_or_else(|| "ultimate_response_missing: 有限な確定総応答がありません".into())
    }
}

#[cfg(test)]
#[path = "ultimate565_tests.rs"]
mod tests;

#[cfg(test)]
#[path = "ultimate565_rc_tests.rs"]
mod rc_tests;
