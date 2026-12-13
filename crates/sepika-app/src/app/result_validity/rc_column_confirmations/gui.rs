use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::{CircleColumnHoopKind, SectionShape};
use sepika_design_jp::MemberKind;
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

use super::{
    BondLayerInput, CheckFinding, ConfirmedCheck, RcColumnConfirmation, RcColumnHinges,
    RcColumnLocalDirection,
};
use crate::app::App;

impl App {
    pub(crate) fn holding_rc_column_confirmations_ui(&mut self, ui: &mut egui::Ui) {
        let model = &self.core.model;
        if !model.sections.iter().any(|section| {
            matches!(
                section.shape,
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
            )
        }) {
            return;
        }
        let dir = self.core.scoped.pushover_view_dir;
        let Some(bundle) = self.core.scoped.results.as_ref() else {
            return;
        };
        let indices: Vec<_> = bundle
            .holding_evaluations
            .iter()
            .enumerate()
            .filter(|(_, input)| input.point.direction == dir)
            .filter(|(_, input)| self.holding_evaluation_is_current(input))
            .filter(|(_, input)| crate::app::rc_wall_shear_limit_reason(&input.run).is_none())
            .map(|(index, _)| index)
            .collect();
        if indices.is_empty() {
            return;
        }
        let points: Vec<_> = indices
            .iter()
            .map(|&index| {
                let input = &bundle.holding_evaluations[index];
                self.earlier_other_collapse_for_run(&input.run)
                    .ok()
                    .flatten()
                    .filter(|_| input.point.purpose == EvaluationPurpose::Ds)
                    .map_or_else(|| input.point.clone(), |other| other.point.clone())
            })
            .collect();

        let bundle = self.core.scoped.results.as_mut().unwrap();
        let mut changed = false;
        for (index, point) in indices.into_iter().zip(points) {
            let input = &mut bundle.holding_evaluations[index];
            let Ok(record) = input.run.confirmed_response(&point, input.point.purpose) else {
                continue;
            };
            let columns: Vec<_> = record
                .members
                .iter()
                .filter_map(|member| {
                    rc_column_section(model, member.elem)
                        .map(|(name, shape)| (member.elem, name, shape))
                })
                .collect();
            if columns.is_empty() {
                continue;
            }
            let for_ds = input.point.purpose == EvaluationPurpose::Ds;
            let purpose = if for_ds {
                "Ds判定"
            } else {
                "保有耐力比較"
            };
            let sign = super::super::holding_run_sign(&input.run);
            let point_key = (purpose, &point.run_id, point.step);
            let label = format!(
                "RC柱の設計者確認 · {purpose}・{:?} {:?}・step {}",
                point.direction, sign, point.step
            );
            egui::CollapsingHeader::new(label)
                .id_salt(point_key)
                .show(ui, |ui| {
                    let Some((elem, shape)) = select_column(ui, &columns) else {
                        return;
                    };
                    let spiral = matches!(
                        shape,
                        SectionShape::RcColumnCircle { rebar, .. }
                            if rebar.hoop.kind == CircleColumnHoopKind::SingleSpiral
                    );
                    let existing = input
                        .rc_column_confirmations
                        .0
                        .get(&point.step)
                        .and_then(|columns| columns.get(&elem));
                    let default = <[RcColumnConfirmation; 2]>::default();
                    let original = existing.unwrap_or(&default);
                    let mut directions = original.clone();
                    let rectangular_rebar = match shape {
                        SectionShape::RcColumnRect { rebar, .. } => Some(rebar),
                        _ => None,
                    };
                    ui.push_id(elem, |ui| {
                        for (direction, axis_label) in [
                            (RcColumnLocalDirection::Y, "局所 y 方向せん断"),
                            (RcColumnLocalDirection::Z, "局所 z 方向せん断"),
                        ] {
                            ui.collapsing(axis_label, |ui| {
                                let confirmation = &mut directions[direction.index()];
                                edit_confirmation(ui, confirmation, spiral);
                                if let Some(rebar) = rectangular_rebar
                                    .filter(|_| confirmation.detailed_bond_yielding().is_some())
                                {
                                    let (edges, counts) = match direction {
                                        RcColumnLocalDirection::Y => (["上側", "下側"], &rebar.x),
                                        RcColumnLocalDirection::Z => (["左側", "右側"], &rebar.y),
                                    };
                                    edit_bond_layers(
                                        ui,
                                        &mut confirmation.bond_layer_inputs,
                                        edges,
                                        counts,
                                    );
                                }
                            });
                        }
                    });
                    if directions == *original {
                        return;
                    }
                    changed = true;
                    let columns = input
                        .rc_column_confirmations
                        .0
                        .entry(point.step)
                        .or_default();
                    if directions == default {
                        columns.remove(&elem);
                    } else {
                        columns.insert(elem, directions);
                    }
                });
        }
        self.core.scoped.staleness.unsaved_changes |= changed;
    }
}

fn rc_column_section(model: &Model, elem_id: ElemId) -> Option<(&str, &SectionShape)> {
    let elem = model.element(elem_id)?;
    if MemberKind::try_of_element(elem, model).ok()? != MemberKind::Column {
        return None;
    }
    let section = model.section(elem.section?)?;
    match section.shape.as_ref()? {
        shape @ (SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) => {
            Some((&section.name, shape))
        }
        _ => None,
    }
}

fn select_column<'a>(
    ui: &mut egui::Ui,
    columns: &[(ElemId, &str, &'a SectionShape)],
) -> Option<(ElemId, &'a SectionShape)> {
    let selected_id = ui.id().with("確認対象のRC柱");
    let mut selected = ui.data(|data| data.get_temp::<ElemId>(selected_id));
    let column_label = |elem: ElemId, name: &str| format!("部材 {} · {}", elem.0, name);
    let label = columns
        .iter()
        .find(|(elem, _, _)| Some(*elem) == selected)
        .map_or_else(
            || "柱を選択".into(),
            |&(elem, name, _)| column_label(elem, name),
        );
    egui::ComboBox::from_id_salt(selected_id)
        .selected_text(label)
        .show_ui(ui, |ui| {
            for &(elem, name, _) in columns {
                ui.selectable_value(&mut selected, Some(elem), column_label(elem, name));
            }
        });
    if let Some(elem) = selected {
        ui.data_mut(|data| data.insert_temp(selected_id, elem));
    }
    columns
        .iter()
        .find(|(elem, _, _)| Some(*elem) == selected)
        .map(|&(elem, _, shape)| (elem, shape))
}

fn edit_confirmation(ui: &mut egui::Ui, confirmation: &mut RcColumnConfirmation, spiral: bool) {
    if ui
        .checkbox(
            &mut confirmation.through_main_bars,
            "照査対象の主筋はすべて通し筋",
        )
        .changed()
        && !confirmation.through_main_bars
    {
        confirmation.bond_layer_inputs = Default::default();
    }
    if spiral {
        ui.checkbox(
            &mut confirmation.spiral_anchorage,
            "一重の円形スパイラル筋の定着を確認",
        );
    }
    ui.horizontal_wrapped(|ui| {
        ui.label("塑性ヒンジ");
        let previous = confirmation.hinges;
        for (status, label) in [
            (RcColumnHinges::Unconfirmed, "その他・未確認"),
            (RcColumnHinges::BothEnds, "両端で曲げ降伏を確認"),
            (
                RcColumnHinges::OneEndWithOtherElastic,
                "片端降伏・他端弾性を確認",
            ),
            (RcColumnHinges::NeitherEnd, "非ヒンジを確認"),
        ] {
            ui.selectable_value(&mut confirmation.hinges, status, label);
        }
        if confirmation.hinges != previous {
            confirmation.hinge_basis.clear();
            confirmation.bond_layer_inputs = Default::default();
        }
    });
    if confirmation.hinges != RcColumnHinges::Unconfirmed {
        ui.add(
            egui::TextEdit::singleline(&mut confirmation.hinge_basis).hint_text("ヒンジの確認根拠"),
        );
    }
    edit_confirmed_check(ui, &mut confirmation.compression, "圧縮破壊の別途照査");
    edit_bond_check(ui, &mut confirmation.detailed_bond);
}

fn edit_bond_check(ui: &mut egui::Ui, check: &mut ConfirmedCheck) {
    if let Some(basis) = check.basis_for(CheckFinding::BrittleFailure) {
        ui.label(format!("付着割裂の別途照査：急激な耐力低下のおそれを確認（{basis}）。この採用点では不適合を上書きできません。"));
        return;
    }
    let key = ui.id().with("付着割裂の別途照査");
    let mut draft = ui
        .data(|data| data.get_temp(key))
        .unwrap_or_else(|| check.clone());
    edit_confirmed_check(ui, &mut draft, "付着割裂の別途照査");
    if draft.finding == CheckFinding::BrittleFailure {
        ui.label("不適合を記録すると、この採用点では上書きできません。");
    }
    let complete = draft.finding == CheckFinding::Unconfirmed || !draft.basis.trim().is_empty();
    if ui
        .add_enabled(
            complete && draft != *check,
            egui::Button::new("付着割裂の照査結果を記録"),
        )
        .clicked()
    {
        *check = draft;
        ui.data_mut(|data| data.remove::<ConfirmedCheck>(key));
    } else {
        ui.data_mut(|data| data.insert_temp(key, draft));
    }
}

fn edit_confirmed_check(ui: &mut egui::Ui, check: &mut ConfirmedCheck, label: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        let previous = check.finding;
        for (finding, label) in [
            (CheckFinding::Unconfirmed, "未確認"),
            (CheckFinding::FailurePrevented, "破壊防止を確認"),
            (CheckFinding::BrittleFailure, "急激な耐力低下のおそれを確認"),
        ] {
            ui.selectable_value(&mut check.finding, finding, label);
        }
        if check.finding != previous {
            check.basis.clear();
        }
    });
    if check.finding != CheckFinding::Unconfirmed {
        ui.add(egui::TextEdit::singleline(&mut check.basis).hint_text("照査根拠"));
    }
}

fn edit_bond_layers(
    ui: &mut egui::Ui,
    inputs: &mut [Vec<BondLayerInput>; 2],
    edges: [&str; 2],
    counts: &[u32],
) {
    ui.collapsing("各段の付着割裂を計算", |ui| {
        for (edge, layers) in edges.into_iter().zip(inputs) {
            ui.collapsing(edge, |ui| {
                layers.resize(counts.len(), BondLayerInput::default());
                for (index, (layer, &count)) in layers.iter_mut().zip(counts).enumerate() {
                    ui.collapsing(
                        format!("第{}段（主筋{}本）", index + 1, count),
                        |ui| {
                            ui.checkbox(&mut layer.confirmed, "最不利となる付着割裂面の条件を確認");
                            if layer.confirmed {
                                ui.add(
                                    egui::DragValue::new(&mut layer.clear_spacing_mm)
                                        .prefix("主筋間のあき ")
                                        .suffix(" mm"),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut layer.minimum_cover_mm)
                                        .prefix("最小かぶり ")
                                        .suffix(" mm"),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut layer.splitting_plane_bar_count)
                                        .prefix("割裂面上の主筋 ")
                                        .suffix(" 本"),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut layer.transverse_area_mm2)
                                        .prefix("割裂面を横切る横補強筋の面積 ")
                                        .suffix(" mm²"),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut layer.transverse_spacing_mm)
                                        .prefix("割裂面を横切る横補強筋の間隔 ")
                                        .suffix(" mm"),
                                );
                                ui.label("横補強筋がなければ、面積と間隔をともに0とします。");
                            }
                        },
                    );
                }
                while layers
                    .last()
                    .is_some_and(|layer| *layer == BondLayerInput::default())
                {
                    layers.pop();
                }
            });
        }
    });
}

#[cfg(test)]
#[test]
fn confirmed_bond_failure_allows_typing_the_full_basis_and_cannot_be_reset() {
    use egui::{Event, PointerButton, Shape};
    let mut check = ConfirmedCheck::default();
    let ctx = egui::Context::default();
    let mut draw = |events| {
        ctx.run_ui(
            egui::RawInput {
                events,
                ..Default::default()
            },
            |ui| {
                edit_bond_check(ui, &mut check);
            },
        )
        .shapes
        .into_iter()
        .filter_map(|shape| match shape.shape {
            Shape::Text(t) => Some((
                t.galley.text().to_owned(),
                t.galley.rect.translate(t.pos.to_vec2()).center(),
            )),
            _ => None,
        })
        .collect::<Vec<_>>()
    };
    for label in [
        "急激な耐力低下のおそれを確認",
        "照査根拠",
        "付着割裂の照査結果を記録",
    ] {
        draw(vec![]);
        let (_, pos) = draw(vec![])
            .into_iter()
            .find(|(text, _)| text == label)
            .unwrap();
        let click = |pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        draw(vec![Event::PointerMoved(pos), click(true)]);
        draw(vec![click(false)]);
        if label == "照査根拠" {
            draw(vec![Event::Text("S".into())]);
            draw(vec![Event::Text("-05".into())]);
        }
    }
    let labels = draw(vec![]);
    assert!(labels
        .iter()
        .all(|(s, _)| s != "未確認" && s != "破壊防止を確認"));
    assert_eq!(check.basis_for(CheckFinding::BrittleFailure), Some("S-05"));
}
