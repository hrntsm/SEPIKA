use super::{holding_analysis_model, holding_point_at_wall_failure, HoldingEvaluationInput};
use crate::app::App;
use sepika_design_jp::joint_wiring::{rc_joint_ds_checks, RcJointDsHistory, RC_JOINT_MIN_ALPHA};
use sepika_solver::nonlinear::pushover::{story_response::EvaluationPurpose, PushoverSign};
use sepika_solver::statics::analysis::SeismicDir;

pub(super) fn default_alpha() -> f64 {
    RC_JOINT_MIN_ALPHA
}

impl App {
    pub fn joint_ds_inputs(&self) -> Vec<usize> {
        let Some(results) = &self.core.scoped.results else {
            return Vec::new();
        };
        if !self.core.model.sections.iter().any(|s| {
            matches!(
                s.shape,
                Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
            )
        }) {
            return Vec::new();
        }
        results
            .holding_evaluations
            .iter()
            .enumerate()
            .filter_map(|(i, input)| {
                (input.point.purpose == EvaluationPurpose::Ds
                    && self.holding_evaluation_is_current(input))
                .then_some(i)
            })
            .collect()
    }

    pub fn joint_ds_rows(&self, input: &HoldingEvaluationInput) -> Result<Vec<String>, String> {
        let model = holding_analysis_model(&self.core.model);
        let run = &input.run;
        let selected =
            holding_point_at_wall_failure(&model, run, &input.point, EvaluationPurpose::Ds)?;
        let point = self
            .earlier_other_collapse_for_run(run)?
            .map_or(selected.as_ref(), |other| &other.point);
        let record = run.confirmed_response(point, EvaluationPurpose::Ds)?;
        let sign = if record.sign == PushoverSign::Positive {
            1.0
        } else {
            -1.0
        };
        let direction = match record.direction {
            SeismicDir::X => [sign, 0.0, 0.0],
            SeismicDir::Y => [0.0, sign, 0.0],
        };
        let history = RcJointDsHistory {
            step: record.step,
            hinges: &run.hinges,
            shear_yields: &run.shear_yields,
            member_history: &run.member_history,
            confirmed: &record.members.iter().map(|r| r.elem).collect(),
        };
        let rows = rc_joint_ds_checks(&model, direction, input.rc_joint_alpha, &history);
        Ok(rows
            .into_iter()
            .map(|(node, result)| {
                let prefix = format!(
                    "Ds step {} 節点 ID {} α={}",
                    record.step, node.0, input.rc_joint_alpha
                );
                match result {
                    Err(reason) => format!("{prefix} 未算定：{reason}"),
                    Ok(check) => format!("{prefix} {}", joint_result(&check)),
                }
            })
            .collect())
    }

    pub(crate) fn rc_joint_ds_report(&self) -> Vec<String> {
        let Some(results) = &self.core.scoped.results else {
            return Vec::new();
        };
        self.joint_ds_inputs()
            .into_iter()
            .flat_map(|i| {
                let input = &results.holding_evaluations[i];
                let label = point_label(input);
                self.joint_ds_rows(input)
                    .unwrap_or_else(|reason| vec![format!("未算定：{reason}")])
                    .into_iter()
                    .map(move |line| format!("{label} {line}"))
            })
            .collect()
    }

    pub fn set_joint_ds_alpha(&mut self, index: usize, alpha: f64) -> Result<(), &'static str> {
        if !alpha.is_finite() || alpha < RC_JOINT_MIN_ALPHA {
            return Err("接合部の応力割増し係数を確認してください");
        }
        if !self.joint_ds_inputs().contains(&index) {
            return Err("現在のDs判定用の評価点を指定してください");
        }
        let input = &mut self
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[index];
        self.core.scoped.staleness.unsaved_changes |= input.rc_joint_alpha != alpha;
        input.rc_joint_alpha = alpha;
        Ok(())
    }

    #[cfg(feature = "gui")]
    pub(crate) fn holding_rc_joint_ds_ui(&mut self, ui: &mut egui::Ui) {
        use sepika_core::section_shape::SectionShape;
        if !self
            .core
            .model
            .sections
            .iter()
            .any(|s| matches!(s.shape, Some(SectionShape::RcBeamRect { .. })))
        {
            return;
        }
        ui.collapsing("RC柱梁接合部の保証設計（Ds算定時）", |ui| {
            ui.label("梁降伏型の十字形を対象とします。全主筋が通ると仮定しており、接合部内で止まる筋があると定着不足を見落とすおそれがあります。");
            ui.label("帯筋は表示した間隔上限に従って配置してください。");
            let indices = self.joint_ds_inputs();
            if indices.is_empty() {
                ui.label("増分解析のDs判定用評価点を採用してください。");
            }
            for i in indices {
                ui.push_id(i, |ui| {
                    let input = &self.core.scoped.results.as_ref().unwrap().holding_evaluations[i];
                    let mut alpha = input.rc_joint_alpha;
                    ui.label(point_label(input));
                    let changed = ui.horizontal(|ui| {
                        ui.label("応力割増し係数 α");
                        ui.add(egui::DragValue::new(&mut alpha)
                            .speed(0.01).range(RC_JOINT_MIN_ALPHA..=f64::MAX)).changed()
                    }).inner;
                    if changed { if let Err(reason) = self.set_joint_ds_alpha(i, alpha) { ui.label(reason); } }
                    let input = &self.core.scoped.results.as_ref().unwrap().holding_evaluations[i];
                    match self.joint_ds_rows(input) {
                        Ok(lines) => for line in lines { ui.label(line); },
                        Err(reason) => { ui.label(format!("未算定：{reason}")); }
                    }
                });
            }
        });
    }
}

fn joint_result(check: &sepika_design_jp::joint_wiring::RcJointDsCheck) -> String {
    let status = if check.passed() { "OK" } else { "NG" };
    let [top, bottom] = check.beams;
    let [top_step, bottom_step] = check.beam_yield_steps;
    let [t, u] = check.tension_n.map(|n| n / 1000.0);
    let bars = if check.diameter_failures.is_empty() {
        "通し筋径 OK".into()
    } else {
        check.diameter_failures.join("、")
    };
    format!(
        "{status} 梁降伏型十字形・全主筋を通し筋と仮定。\
         上端引張 梁 ID {}（実柱面で降伏 step {top_step}）、下端引張 梁 ID {}（実柱面で降伏 step {bottom_step}）。\
         T={t:.3} kN、T′={u:.3} kN、Qcu={:.3} kN、設計用せん断力={:.3} kN、\
         bj={:.1} mm、せん断耐力={:.3} kN、せん断検定比={:.4}。{}。{bars}",
        top.0,
        bottom.0,
        check.column_shear_n / 1000.0,
        check.demand_n / 1000.0,
        check.width_mm,
        check.strength_n / 1000.0,
        check.demand_n / check.strength_n,
        check.hoop,
    )
}

fn point_label(input: &HoldingEvaluationInput) -> String {
    let sign = if input.conditions.push_sign == PushoverSign::Positive {
        "正"
    } else {
        "負"
    };
    format!(
        "{:?}方向{sign}加力 run ID {}",
        input.point.direction, input.point.run_id
    )
}
