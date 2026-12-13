use super::*;
use sepika_core::section_shape::SectionShape;
use sepika_core::units::to_display::{force_kn, moment_kn_m};
use sepika_design_jp::MemberKind;

impl App {
    pub(crate) fn rc_beam_hinge_shear_ui(&mut self, ui: &mut egui::Ui) {
        ui.collapsing("RC梁の方向別両端降伏枝（QD2）", |ui| {
            egui::ScrollArea::vertical()
                .id_salt("beam_qd2")
                .max_height(300.0)
                .show(ui, |ui| self.beam_inputs(ui));
        });
    }

    pub(super) fn beam_inputs(&mut self, ui: &mut egui::Ui) {
        ui.label("各加力方向の直近の増分解析から確定stepを指定します。保有耐力比較・終局判定・余裕度には反映しません。");
        let model = &self.core.model;
        let beams: Vec<_> = model
            .elements
            .iter()
            .filter_map(|elem| {
                let section = model.element_section(elem)?;
                (matches!(section.shape, Some(SectionShape::RcBeamRect { .. }))
                    && MemberKind::try_of_element(elem, model).ok()? == MemberKind::Girder)
                    .then(|| (elem.id, format!("部材 {} · {}", elem.id.0, section.name)))
            })
            .collect();
        let Some(&(first, _)) = beams.first() else {
            ui.label("未算定：矩形RC大梁がありません");
            return;
        };
        let key = ui.id().with("beam_qd2_selection");
        let (mut id, mut axis) = ui
            .data(|d| d.get_temp(key))
            .unwrap_or((first, self.core.scoped.pushover_view_dir));
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt(key)
                .selected_text(
                    beams
                        .iter()
                        .find(|(elem, _)| *elem == id)
                        .map_or("梁を選択", |(_, s)| s.as_str()),
                )
                .show_ui(ui, |ui| {
                    for (elem, name) in &beams {
                        ui.selectable_value(&mut id, *elem, name);
                    }
                });
            ui.selectable_value(&mut axis, SeismicDir::X, "X軸");
            ui.selectable_value(&mut axis, SeismicDir::Y, "Y軸");
        });
        ui.data_mut(|d| d.insert_temp(key, (id, axis)));
        let Some(elem) = model
            .element(id)
            .filter(|_| beams.iter().any(|b| b.0 == id))
        else {
            return;
        };
        match face_positions(model, id) {
            Ok([i, j]) => {
                ui.label(format!(
                    "実柱面（i端から） i / j = {i} / {j} mm、内法 {} mm",
                    j - i
                ));
            }
            Err(reason) => {
                ui.label(format!("{axis:?}軸 正・負とも未算定：{reason}"));
                return;
            }
        }
        if let [Ok(top), Ok(bottom)] =
            [true, false].map(|side| rc_beam_face_capacity(model, elem, side))
        {
            ui.label(format!("降伏照合用の略算耐力（局所上 / 下） {:.3} / {:.3} kN·m（参考、上限には使えません）",moment_kn_m(top),moment_kn_m(bottom)));
        }
        let Some(bundle) = &self.core.scoped.results else {
            ui.label(format!(
                "{axis:?}軸 正・負とも未算定：初期重力を含む増分解析が必要です"
            ));
            return;
        };
        let original = bundle
            .rc_beam_confirmations
            .get(&id)
            .cloned()
            .unwrap_or_default();
        let mut beam = original.clone();
        let axis_index = usize::from(axis == SeismicDir::Y);
        ui.push_id(id, |ui| {
            edit_pair(
                ui,
                "全方向共通の単純支持 Q0（局所Qy、符号付き）[kN]",
                &mut beam.q0_kn,
            );
            ui.checkbox(
                &mut beam.envelope,
                "選択長期組合せ・同じ実柱面間で内法全体の常時せん断が両端値の範囲内",
            );
            if beam.q0_kn != original.q0_kn || beam.envelope != original.envelope {
                for direction in beam.by_axis.iter_mut().flatten() {
                    direction.confirmed = None;
                }
            }
            for (side, sign, label) in [
                (0, PushoverSign::Positive, "正"),
                (1, PushoverSign::Negative, "負"),
            ] {
                ui.separator();
                ui.push_id((axis_index, side), |ui| {
                    ui.strong(format!("{axis:?}軸 {label}加力"));
                    let run = match self.beam_run(axis, sign) {
                        Ok(run) => run,
                        Err(reason) => {
                            ui.label(format!("未算定：{reason}"));
                            return;
                        }
                    };
                    let mut direction = beam.by_axis[axis_index][side].clone();
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!(
                            "run {} ・ 確定step",
                            run.wall_run.as_ref().unwrap().run_id
                        ));
                        ui.add(
                            egui::DragValue::new(&mut direction.input.step)
                                .range(0..=run.steps.len().saturating_sub(1) as u32),
                        );
                    });
                    let step = direction.input.step;
                    if let Some(issue) = run.member_design_unavailable_at(step) {
                        ui.colored_label(
                            crate::theme::SECONDARY_AMBER,
                            format!("保有耐力比較への採用不可：{issue}"),
                        );
                    }
                    for location in [Some(true), Some(false), None] {
                        if let Some(issue) = run
                            .shear_diagnostics
                            .iter()
                            .filter(|issue| {
                                issue.is_rc
                                    && issue.elem == id
                                    && issue.step <= step
                                    && issue.at_i == location
                            })
                            .min_by_key(|issue| issue.step)
                        {
                            ui.colored_label(
                                crate::theme::SECONDARY_AMBER,
                                format!(
                                    "選択梁 ID {} {} のせん断照査（step {}）：{}",
                                    id.0,
                                    issue.location(),
                                    issue.step,
                                    issue.reason
                                ),
                            );
                        }
                    }
                    let evidence = self.beam_evidence(id, axis, sign, step);
                    if let Ok(current) = &evidence {
                        let [mi, mj] = current.moments_nmm.map(moment_kn_m);
                        ui.label(format!(
                            "実柱面の作用 Mz（i / j） {mi:.3} / {mj:.3} kN·m（参考）"
                        ));
                    }
                    edit_direction(ui, &mut direction.input);
                    if direction.input != original.by_axis[axis_index][side].input {
                        direction.confirmed = None;
                    }
                    let candidate =
                        evidence.and_then(|ev| ev.evaluate(model, &beam, &direction.input));
                    if ui
                        .add_enabled(candidate.is_ok(), egui::Button::new("この方向を確認"))
                        .clicked()
                    {
                        direction.confirmed =
                            candidate.as_ref().ok().map(|(_, digest)| digest.clone());
                    }
                    ui.label(match direction.checked(candidate) {
                        Ok(result) => result_text(&result),
                        Err(reason) => format!("未算定：{reason}"),
                    });
                    beam.by_axis[axis_index][side] = direction;
                });
            }
        });
        if beam != original {
            self.core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .rc_beam_confirmations
                .insert(id, beam);
            self.core.scoped.staleness.unsaved_changes = true;
        }
    }
}

fn edit_pair(ui: &mut egui::Ui, label: &str, values: &mut [String; 2]) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        for (end, value) in ["i", "j"].into_iter().zip(values) {
            ui.label(end);
            ui.add(egui::TextEdit::singleline(value).desired_width(80.0));
        }
    });
}

fn edit_direction(ui: &mut egui::Ui, input: &mut DirectionInput) {
    ui.horizontal_wrapped(|ui| {
        ui.label("局所引張側");
        ui.radio_value(&mut input.i_top, Some(true), "i上・j下");
        ui.radio_value(&mut input.i_top, Some(false), "i下・j上");
    });
    edit_pair(ui, "曲げ耐力上限（正値）[kN·m]", &mut input.bounds_kn_m);
    ui.checkbox(
        &mut input.bars_and_anchorage,
        "単一要素・ハンチなし。両端の実配筋・定着・材料強度・係数を反映した上限",
    );
    ui.checkbox(
        &mut input.support_transfer,
        "両実柱面の位置・直接支持と、接合部での上限までの強軸曲げ伝達を確認",
    );
    ui.checkbox(
        &mut input.mechanism,
        "せん断など他の破壊より両端曲げ降伏が先行することを別途確認。内法の地震時せん断は両端曲げだけで釣り合う",
    );
    ui.horizontal_wrapped(|ui| {
        ui.label("確認根拠（資料名・改訂、せん断先行なし、上限・Q0の出典）");
        ui.text_edit_singleline(&mut input.reference);
    });
}

fn result_text(result: &RcUltimateBeamHingeShear) -> String {
    let [qi, qj] = result.q0_n.map(force_kn);
    let [di, dj] = result.qd2_at_upper_bound_n.map(force_kn);
    let qy = force_kn(result.qy_at_upper_bound_n);
    let upper = result.max_abs_qd2_bound_n.ceil();
    format!("参考 [kN] Q0(i/j) = {qi:.3} / {qj:.3}、曲げ上限時 Qy = {qy:.3}、QD2(i/j) = {di:.3} / {dj:.3}\n方向別絶対需要上限（相殺を考慮、N切上げ） {upper:.0} N")
}
