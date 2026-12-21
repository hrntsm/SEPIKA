use sepika_app::analysis::EvaluationPurpose;
use sepika_app::ids::ElemId;
use sepika_app::model::{CircleColumnHoopKind, SectionShape};

use crate::app::App;
use sepika_app::design::{
    BondLayerInput, CheckFinding, ConfirmedCheck, RcColumnConfirmation, RcColumnHinges,
    RcColumnLocalDirection,
};

impl App {
    pub(crate) fn holding_rc_column_confirmations_ui(&mut self, ui: &mut egui::Ui) {
        self.session.edit_column_confirmations(|input| {
            let point = input.point;
            let for_ds = point.purpose == EvaluationPurpose::Ds;
            let purpose = if for_ds {
                "Ds判定"
            } else {
                "保有耐力比較"
            };
            let sign = input.sign;
            let point_key = (purpose, &point.run_id, point.step);
            let label = format!(
                "RC柱の設計者確認 · {purpose}・{:?} {:?}・step {}",
                point.direction, sign, point.step
            );
            egui::CollapsingHeader::new(label)
                .id_salt(point_key)
                .show(ui, |ui| {
                    let (elem, shape) = select_column(ui, input.columns)?;
                    let spiral = matches!(
                        shape,
                        SectionShape::RcColumnCircle { rebar, .. }
                            if rebar.hoop.kind == CircleColumnHoopKind::SingleSpiral
                    );
                    let existing = input.confirmations.and_then(|columns| columns.get(&elem));
                    let default = <[RcColumnConfirmation; 2]>::default();
                    let original = existing.unwrap_or(&default);
                    let mut directions = original.clone();
                    let layout = input.cutoff_layout(elem);
                    let ends = input.end_shapes(elem);
                    let rectangular_rebar = match shape {
                        SectionShape::RcColumnRect { rebar, .. } => Some(rebar),
                        _ => None,
                    };
                    ui.push_id(elem, |ui| {
                        match &layout {
                            Ok(Some(layout)) => show_cutoff_lengths(ui, layout),
                            Err(reason) => { ui.label(format!("主筋の連続性は別途照査（{reason}）")); }
                            Ok(None) => {}
                        }
                        for (direction, axis_label) in [
                            (RcColumnLocalDirection::Y, "局所 y 方向せん断"),
                            (RcColumnLocalDirection::Z, "局所 z 方向せん断"),
                        ] {
                            ui.collapsing(axis_label, |ui| {
                                let confirmation = &mut directions[direction.index()];
                                edit_confirmation(ui, confirmation, spiral, matches!(layout, Ok(None)));
                                if rectangular_rebar.is_some() {
                                    ui.checkbox(
                                        &mut confirmation.slit_wing_anchorage,
                                        "梁際スリットのある袖壁の定着・一体性と偏心の影響を確認",
                                    );
                                }
                                let cutoffs = layout.as_ref().ok().and_then(|layout| layout.as_ref());
                                if let Some(rebar) = rectangular_rebar
                                    .filter(|_| cutoffs.is_some() || confirmation.detailed_bond_yielding().is_some())
                                {
                                    let (edges, counts) = match direction {
                                        RcColumnLocalDirection::Y => (["上側", "下側"], &rebar.x),
                                        RcColumnLocalDirection::Z => (["左側", "右側"], &rebar.y),
                                    };
                                    let mut envelope = counts.clone();
                                    for (side,end) in ends.into_iter().enumerate() {
                                        if let Some(SectionShape::RcColumnRect { rebar, .. }) = end {
                                            let local = match direction {
                                                RcColumnLocalDirection::Y => &rebar.x,
                                                RcColumnLocalDirection::Z => &rebar.y,
                                            };
                                            if let Some(layout) = cutoffs.filter(|_| local != counts) {
                                                edit_intersection(ui, confirmation, layout,side);
                                            }
                                            envelope.resize(envelope.len().max(local.len()), 0);
                                            for (max, &count) in envelope.iter_mut().zip(local) {
                                                *max = (*max).max(count);
                                            }
                                        }
                                    }
                                    if cutoffs.is_some() {
                                        ui.label("各段の最大本数を表示します。両端、通し筋、打切り筋と重なり区間に共通する最不利条件を指定してください。");
                                    }
                                    edit_bond_layers(
                                        ui,
                                        &mut confirmation.bond_layer_inputs,
                                        edges,
                                        &envelope,
                                    );
                                }
                            });
                        }
                    });
                    Some((elem, directions))
                })
                .body_returned
                .flatten()
        });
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

fn show_cutoff_lengths(ui: &mut egui::Ui, layout: &sepika_app::design::RcColumnCutoffLayout) {
    ui.label(format!(
        "最大内法 H₀ = {:.1} mm、通し筋 {} 本。位置は実材軸 i 端からの距離です。",
        layout.maximum_height_mm, layout.through_count
    ));
    for (side, name) in ["i", "j"].into_iter().enumerate() {
        if layout.extra_count[side] == 0 {
            continue;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "{name}端 追加 {} 本、起点 {:.1} mm",
                layout.extra_count[side], layout.origins_mm[side]
            ));
            if let Some(standard) = layout.standard_length_mm[side] {
                ui.label(format!("標準長 {standard:.1} mm"));
            }
            if let Some(length) = layout.specified_length_mm[side] {
                ui.label(format!("指定実長 {length:.1} mm"));
            }
        });
    }
    let positions = layout.positions_mm();
    for (name, pos) in ["i", "j"].into_iter().zip(positions) {
        match pos {
            Ok(Some(x)) => {
                ui.label(format!("{name}端筋の打切り位置 {x:.1} mm"));
            }
            Err(reason) => {
                ui.label(format!("{name}端 {reason}"));
            }
            Ok(None) => {}
        }
    }
    if let [Ok(Some(i)), Ok(Some(j))] = positions {
        if i > j {
            let Some(count) = layout.bar_count_at_mm(j.midpoint(i)) else {
                return;
            };
            ui.label(format!(
                        "両端筋の重なり {:.1} mm、通し筋を含め {count} 本。重なり部のあきと拘束条件を確認してください。",
                        i - j
                    ));
        }
    }
}

fn edit_intersection(
    ui: &mut egui::Ui,
    confirmation: &mut RcColumnConfirmation,
    layout: &sepika_app::design::RcColumnCutoffLayout,
    side: usize,
) {
    let name = ["i", "j"][side];
    ui.collapsing(format!("{name} 端の打切り筋の不要断面"), |ui| {
        let input = &mut confirmation.cutoffs[side];
        ui.add(
            egui::DragValue::new(&mut input.check_from_face_mm)
                .prefix(format!("{name} 端内法面から検定断面まで "))
                .suffix(" mm"),
        );
        ui.add(
            egui::DragValue::new(&mut input.check_moment_kn_m)
                .prefix("検定断面曲げ（符号付き） ")
                .suffix(" kN·m"),
        );
        let point = &mut input.intersection;
        ui.label("通し筋だけの許容曲げと、軸力を考慮した当該方向の曲げ分布との交点を指定します。");
        ui.add(
            egui::DragValue::new(&mut point.position_mm)
                .prefix("i 端内法面から ")
                .suffix(" mm"),
        );
        ui.add(
            egui::DragValue::new(&mut point.allowable_kn_m)
                .prefix("許容曲げ（絶対値） ")
                .suffix(" kN·m"),
        );
        ui.add(
            egui::DragValue::new(&mut point.moment_kn_m)
                .prefix("交点曲げ（符号付き） ")
                .suffix(" kN·m"),
        );
        ui.add(egui::TextEdit::singleline(&mut point.reference).hint_text("計算根拠・参照資料"));
        ui.checkbox(
            &mut point.same_conditions,
            "当該採用点・検定面・配筋・降伏条件に対応する最不利な交点を確認",
        );
        if let Some((length, distance)) = layout.distances_mm(side, input) {
            ui.label(format!(
                "検定面から打切りまで {length:.1} mm、不要断面まで {distance:.1} mm"
            ));
        } else {
            ui.label("不要断面は未確認です。");
        }
    });
}

fn edit_confirmation(
    ui: &mut egui::Ui,
    confirmation: &mut RcColumnConfirmation,
    spiral: bool,
    through_possible: bool,
) {
    if through_possible
        && ui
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
