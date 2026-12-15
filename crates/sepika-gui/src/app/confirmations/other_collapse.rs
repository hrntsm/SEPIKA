use super::*;
use sepika_job::holding::points::{has_horizontal_load, OtherCollapseScope};
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

#[derive(Clone)]
struct CollapseInput {
    step: u32,
    scope: OtherCollapseScope,
    reference: String,
}

impl App {
    pub(crate) fn holding_other_collapse_ui(&mut self, ui: &mut egui::Ui) {
        let dir = self.session.core.scoped.pushover_view_dir;
        let sign = self.session.core.analysis_cfg.push_sign;
        let Some((index, saved)) = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|bundle| {
                bundle
                    .holding_evaluations
                    .iter()
                    .enumerate()
                    .find(|(_, saved)| {
                        saved.point.purpose == EvaluationPurpose::Ds
                            && saved.point.direction == dir
                            && saved.conditions.push_sign == sign
                            && (saved.run.rc_wall_shear_break().is_some()
                                || saved.run.has_brittle_break())
                            && self.holding_evaluation_is_current(saved)
                    })
            })
        else {
            return;
        };
        let mut action = None;
        ui.collapsing("別途確認した他の崩壊形", |ui| {
            let model = holding_analysis_model(&self.session.core.model);
            let Ok(Some(failure_step)) = sepika_job::holding::points::validated_shear_step(&model, &saved.run, dir) else {
                ui.label("同じrunのRC部材せん断破壊時点を確認できません。");
                return;
            };
            let Some(first_step) = saved.run.steps.iter()
                .position(|step| has_horizontal_load(step.load_factor)) else {
                ui.label("水平加力後の確定ステップがありません。");
                return;
            };
            let first_step = first_step as u32;
            let confirmed = saved.other_collapse.as_ref();
            if let Some(confirmed) = confirmed {
                ui.label(confirmed.describe());
                if ui.button("設計者確認を取り消す").clicked() {
                    action = Some(None);
                }
            }
            ui.label(format!(
                "最初に成立した崩壊形を別途照査し、登録します。指定RC梁・柱では初到達と同じ時点の確認も対象です。RC部材のせん断破壊はstep {}です。",
                failure_step
            ));
            let id = ui.make_persistent_id(("confirmed_other_collapse", &saved.point.run_id));
            let mut draft = ui.data(|data| data.get_temp::<CollapseInput>(id)).unwrap_or_else(|| {
                confirmed.map_or_else(
                    || CollapseInput { step: first_step, scope: OtherCollapseScope::Whole, reference: String::new() },
                    |confirmed| CollapseInput {
                        step: confirmed.point.step,
                        scope: confirmed.scope.clone(),
                        reference: confirmed.reference.clone(),
                    },
                )
            });
            ui.horizontal(|ui| {
                ui.label("確定step");
                ui.add(egui::DragValue::new(&mut draft.step).range(first_step..=failure_step));
                egui::ComboBox::from_id_salt("other_collapse_scope")
                    .selected_text(draft.scope.label())
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(matches!(draft.scope, OtherCollapseScope::Whole), "全体崩壊").clicked() {
                            draft.scope = OtherCollapseScope::Whole;
                        }
                        if ui.selectable_label(matches!(draft.scope, OtherCollapseScope::Stories(_)), "部分崩壊").clicked() {
                            draft.scope = OtherCollapseScope::Stories(Vec::new());
                        }
                        if ui.selectable_label(matches!(draft.scope, OtherCollapseScope::Local { .. }), "局部崩壊").clicked() {
                            draft.scope = OtherCollapseScope::Local { layer: 0, member: ElemId(0) };
                        }
                    });
                match &mut draft.scope {
                    OtherCollapseScope::Whole | OtherCollapseScope::Stories(_) => {}
                    OtherCollapseScope::Local { layer, .. } => {
                        ui.label("層番号");
                        let mut number = *layer + 1;
                        if ui.add(egui::DragValue::new(&mut number).range(1..=model.layers().len())).changed() {
                            *layer = number - 1;
                        }
                    }
                }
                if let OtherCollapseScope::Local { member, .. } = &mut draft.scope {
                    ui.label("部材ID");
                    ui.add(egui::DragValue::new(&mut member.0));
                }
            });
            if let OtherCollapseScope::Stories(indices) = &mut draft.scope {
                ui.horizontal_wrapped(|ui| {
                    ui.label("対象層");
                    for layer in model.layers().iter().filter(|layer| crate::summary::is_above_ground(layer)) {
                        let mut selected = indices.contains(&layer.index);
                        if ui.checkbox(&mut selected, format!("{}（層{}）", layer.name, layer.index + 1)).changed() {
                            if selected {
                                indices.push(layer.index);
                                indices.sort_unstable();
                            } else {
                                indices.retain(|&index| index != layer.index);
                            }
                        }
                    }
                });
            }
            ui.horizontal(|ui| {
                ui.label("根拠資料の参照");
                ui.text_edit_singleline(&mut draft.reference);
            });
            if ui.add_enabled(!draft.reference.trim().is_empty(), egui::Button::new("別途照査の設計者確認を登録")).clicked() {
                action = Some(Some((draft.step, draft.scope.clone(), draft.reference.clone())));
            }
            ui.data_mut(|data| data.insert_temp(id, draft));
        });
        if let Some(confirmation) = action {
            if let Err(reason) = self.session.set_other_collapse(index, confirmation) {
                self.report_error(reason);
            }
        }
    }
}
